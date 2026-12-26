// SPDX-License-Identifier: MIT
// OunceControl — Switch 2 (23.0.1) Multi-Controller Bridge — Homebrew Rumble Preload Shim
// Deployed to: sdmc:/kaihen/preload/libounce_control_rumble.so
// Hooks hidSendVibrationValue / hidSendVibrationValues via dlsym(RTLD_NEXT, ...)
// and forwards the 4 HD Rumble floats to "ounce-control" Cmd 5 (PushRumbleFloats).

#include <dlfcn.h>
#include <kaihen.h>
#include <switch.h>

#include <atomic>
#include <cmath>
#include <cstdint>
#include <cstring>

#include "ps5_protocol.hpp"

namespace {

using RealSendOneFn = Result (*)(HidVibrationDeviceHandle, const ::HidVibrationValue*);
using RealSendManyFn = Result (*)(const HidVibrationDeviceHandle*, const ::HidVibrationValue*, s32);

std::atomic<RealSendOneFn> g_real_send_one{nullptr};
std::atomic<RealSendManyFn> g_real_send_many{nullptr};

// Fast state lock: protects ONLY in-memory handle/bucket state (NEVER held across IPC!).
Mutex g_state_lock{};
// Dedicated IPC lock: serializes kaihen/plugin open + PushRumbleFloats + close IPCs.
// Strict lock order: g_ipc_lock -> g_state_lock (never acquire g_ipc_lock while holding g_state_lock).
Mutex g_ipc_lock{};
std::atomic<uint32_t> g_dirty_mask{0};

Service g_plugin_session{};
uint64_t g_next_retry_tick = 0;

struct SideRumbleState {
    uint32_t handle{0};
    float amp_low{0.0f};
    float freq_low{160.0f};
    float amp_high{0.0f};
    float freq_high{320.0f};
    uint64_t updated_tick{0};
    bool active{false};
};

struct NpadBucketState {
    uint64_t last_push_tick{0};
    uint64_t window_start_tick{0};
    uint32_t fallback_handle{0};
    uint16_t nonzero_mask{0};
    uint16_t last_sent_nonzero_mask{0};
    uint16_t dirty_handle_mask{0};
    uint16_t window_pushed_mask{0};
    uint16_t last_q_freq_low{0};
    uint16_t last_q_freq_high{0};
    uint8_t last_q_amp_low{0};
    uint8_t last_q_amp_high{0};
    bool last_sent_zero{true};
    bool dirty{false};
    bool in_flight{false};
};

struct PendingBucketPush {
    ps5::Ps5PushRumbleRequest req{};
    uint16_t q_freq_low{0};
    uint16_t q_freq_high{0};
    uint16_t nonzero_mask{0};
    uint16_t dirty_handle_mask{0};
    uint8_t bucket_idx{0};
    uint8_t q_amp_low{0};
    uint8_t q_amp_high{0};
    bool is_zero{false};
    bool reset_window{true};
};

enum class PrepareStatus : uint8_t {
    Drop = 0,
    Defer = 1,
    Push = 2,
};

constexpr size_t kMaxTrackedHandles = 16;
// Buckets 0..7 = NpadId No1..No8, 8 = Handheld (0x20), 9 = Other/unknown
constexpr size_t kMaxNpadBuckets = 10;
SideRumbleState g_handles[kMaxTrackedHandles]{};
NpadBucketState g_buckets[kMaxNpadBuckets]{};

constexpr uint64_t kRetryBackoffNs = 2'000'000'000ULL;
constexpr uint64_t kSideStaleNs = 500'000'000ULL;
constexpr uint64_t kMinPushIntervalNs = 4'000'000ULL;     // 250 Hz cap on changing non-zero rumble
constexpr uint64_t kSteadyKeepaliveNs = 400'000'000ULL;   // < 500 ms handheld hold & << 1500 ms docked watchdog

size_t npadBucketIndex(uint32_t vib_handle) noexcept {
    const uint32_t npad_id = (vib_handle >> 8) & 0xFFu;
    if (npad_id < 8u) {
        return static_cast<size_t>(npad_id);
    }
    if (npad_id == 0x20u) {
        return 8u;
    }
    return 9u;
}

__attribute__((constructor)) void ps5RumblePreloadInit() {
    mutexInit(&g_state_lock);
    mutexInit(&g_ipc_lock);
    g_dirty_mask.store(0u, std::memory_order_relaxed);
    for (size_t i = 0; i < kMaxTrackedHandles; ++i) {
        g_handles[i] = SideRumbleState{};
    }
    for (size_t b = 0; b < kMaxNpadBuckets; ++b) {
        g_buckets[b] = NpadBucketState{};
    }
}

__attribute__((destructor)) void ps5RumblePreloadExit() {
    mutexLock(&g_ipc_lock);
    if (serviceIsActive(&g_plugin_session)) {
        serviceClose(&g_plugin_session);
    }
    g_next_retry_tick = 0;

    mutexLock(&g_state_lock);
    g_dirty_mask.store(0u, std::memory_order_release);
    for (size_t i = 0; i < kMaxTrackedHandles; ++i) {
        g_handles[i] = SideRumbleState{};
    }
    for (size_t b = 0; b < kMaxNpadBuckets; ++b) {
        g_buckets[b] = NpadBucketState{};
    }
    mutexUnlock(&g_state_lock);

    mutexUnlock(&g_ipc_lock);
}

RealSendOneFn resolveSendOne() noexcept {
    RealSendOneFn fn = g_real_send_one.load(std::memory_order_acquire);
    if (!fn) {
        fn = reinterpret_cast<RealSendOneFn>(dlsym(RTLD_NEXT, "hidSendVibrationValue"));
        g_real_send_one.store(fn, std::memory_order_release);
    }
    return fn;
}

RealSendManyFn resolveSendMany() noexcept {
    RealSendManyFn fn = g_real_send_many.load(std::memory_order_acquire);
    if (!fn) {
        fn = reinterpret_cast<RealSendManyFn>(dlsym(RTLD_NEXT, "hidSendVibrationValues"));
        g_real_send_many.store(fn, std::memory_order_release);
    }
    return fn;
}

bool ensurePluginSessionIpcLocked(uint64_t now) noexcept {
    if (serviceIsActive(&g_plugin_session)) {
        return true;
    }

    if (now < g_next_retry_tick) {
        return false;
    }

    Service ro{};
    Service hen{};
    // kaihenGetRoSession() returns a borrowed handle: NEVER close `ro`.
    Result rc = kaihenGetRoSession(&ro);
    if (R_SUCCEEDED(rc)) {
        rc = kaihenOpenHomebrewSession(&ro, &hen);
    }
    if (R_SUCCEEDED(rc)) {
        HenPluginName plugin_name{};
        std::strncpy(plugin_name.name, ps5::kPs5PluginName, sizeof(plugin_name.name) - 1);
        rc = henOpenPlugin(&hen, &plugin_name, &g_plugin_session);
        serviceClose(&hen);
    }

    if (R_FAILED(rc)) {
        g_next_retry_tick = now + armNsToTicks(kRetryBackoffNs);
        return false;
    }
    return true;
}

float sanitizeAmp(float amp) noexcept {
    if (!std::isfinite(amp) || amp <= 0.0f) {
        return 0.0f;
    }
    return amp > 1.0f ? 1.0f : amp;
}

float sanitizeFreq(float freq, float fallback) noexcept {
    return std::isfinite(freq) ? freq : fallback;
}

uint8_t quantizeAmpU8(float amp) noexcept {
    const float scaled = amp * 255.0f + 0.5f;
    if (scaled <= 0.0f) {
        return 0u;
    }
    if (scaled >= 255.0f) {
        return 255u;
    }
    return static_cast<uint8_t>(scaled);
}

uint16_t quantizeFreqU16(float freq) noexcept {
    if (freq <= 0.0f) {
        return 0u;
    }
    if (freq >= 65535.0f) {
        return 65535u;
    }
    return static_cast<uint16_t>(freq + 0.5f);
}

bool updateSideStateLocked(uint32_t vib_handle,
                           float raw_amp_low,
                           float raw_freq_low,
                           float raw_amp_high,
                           float raw_freq_high,
                           uint64_t now) noexcept {
    const float amp_low = sanitizeAmp(raw_amp_low);
    const float amp_high = sanitizeAmp(raw_amp_high);
    const bool is_zero = (amp_low == 0.0f && amp_high == 0.0f);
    const size_t b = npadBucketIndex(vib_handle);
    NpadBucketState& bk = g_buckets[b];

    // Zero-idle fast path: if incoming vibration is zero and this bucket is already idle
    // (last push was zero, no active non-zero handles remain, nothing dirty/in-flight),
    // skip handle-table work, g_dirty_mask, and drainDirtyBucketsIpc() entirely.
    if (is_zero && bk.last_sent_zero && bk.nonzero_mask == 0u &&
        !bk.dirty && !bk.in_flight) {
        return false;
    }

    // Key by exact vibration handle (not `(handle >> 16) & 1`) so an idle Handheld
    // handle (0x00002004) writing 0.0 never overwrites an active Player 1 handle (0x00000003).
    size_t slot = kMaxTrackedHandles;
    size_t free_slot = kMaxTrackedHandles;
    size_t oldest_slot = 0;
    for (size_t i = 0; i < kMaxTrackedHandles; ++i) {
        if (g_handles[i].active && g_handles[i].handle == vib_handle) {
            slot = i;
            break;
        }
        if (!g_handles[i].active) {
            if (free_slot == kMaxTrackedHandles) {
                free_slot = i;
            }
        } else if (g_handles[i].updated_tick < g_handles[oldest_slot].updated_tick) {
            oldest_slot = i;
        }
    }
    if (slot == kMaxTrackedHandles) {
        slot = (free_slot < kMaxTrackedHandles) ? free_slot : oldest_slot;
    }
    SideRumbleState& st = g_handles[slot];
    const uint16_t slot_bit = static_cast<uint16_t>(1u << slot);
    if (st.active) {
        const size_t prev_b = npadBucketIndex(st.handle);
        g_buckets[prev_b].nonzero_mask = static_cast<uint16_t>(g_buckets[prev_b].nonzero_mask & ~slot_bit);
        if (prev_b != b) {
            g_buckets[prev_b].dirty_handle_mask =
                static_cast<uint16_t>(g_buckets[prev_b].dirty_handle_mask & ~slot_bit);
            g_buckets[prev_b].window_pushed_mask =
                static_cast<uint16_t>(g_buckets[prev_b].window_pushed_mask & ~slot_bit);
        }
    }
    st.handle = vib_handle;
    st.amp_low = amp_low;
    st.freq_low = sanitizeFreq(raw_freq_low, 160.0f);
    st.amp_high = amp_high;
    st.freq_high = sanitizeFreq(raw_freq_high, 320.0f);
    st.updated_tick = now;
    st.active = true;
    if (!is_zero) {
        bk.nonzero_mask = static_cast<uint16_t>(bk.nonzero_mask | slot_bit);
    }
    bk.dirty_handle_mask = static_cast<uint16_t>(bk.dirty_handle_mask | slot_bit);
    return true;
}

PrepareStatus prepareBucketRumbleLocked(size_t bucket_idx,
                                        uint32_t fallback_handle,
                                        uint64_t now,
                                        PendingBucketPush& out_push) noexcept {
    if (bucket_idx >= kMaxNpadBuckets) {
        return PrepareStatus::Drop;
    }
    const uint64_t stale_ticks = armNsToTicks(kSideStaleNs);
    const uint64_t min_push_ticks = armNsToTicks(kMinPushIntervalNs);
    const uint64_t dedup_keepalive_ticks = armNsToTicks(kSteadyKeepaliveNs);

    uint32_t chosen_handle = fallback_handle;
    float best_low = 0.0f;
    float best_low_freq = 160.0f;
    float best_high = 0.0f;
    float best_high_freq = 320.0f;

    for (size_t i = 0; i < kMaxTrackedHandles; ++i) {
        SideRumbleState& st = g_handles[i];
        if (!st.active) {
            continue;
        }
        if (now > st.updated_tick && (now - st.updated_tick) > stale_ticks) {
            const size_t stale_b = npadBucketIndex(st.handle);
            const uint16_t stale_bit = static_cast<uint16_t>(1u << i);
            g_buckets[stale_b].nonzero_mask =
                static_cast<uint16_t>(g_buckets[stale_b].nonzero_mask & ~stale_bit);
            g_buckets[stale_b].dirty_handle_mask =
                static_cast<uint16_t>(g_buckets[stale_b].dirty_handle_mask & ~stale_bit);
            g_buckets[stale_b].window_pushed_mask =
                static_cast<uint16_t>(g_buckets[stale_b].window_pushed_mask & ~stale_bit);
            st.active = false;
            st.amp_low = 0.0f;
            st.amp_high = 0.0f;
            continue;
        }
        if (npadBucketIndex(st.handle) != bucket_idx) {
            continue;
        }
        if (st.amp_low > best_low) {
            best_low = st.amp_low;
            best_low_freq = st.freq_low;
            chosen_handle = st.handle;
        }
        if (st.amp_high > best_high) {
            best_high = st.amp_high;
            best_high_freq = st.freq_high;
            if (best_low == 0.0f) {
                chosen_handle = st.handle;
            }
        }
    }

    NpadBucketState& bk = g_buckets[bucket_idx];
    const bool is_zero = (best_low == 0.0f && best_high == 0.0f);
    // Suppress redundant consecutive zeros per npad_id (including idle initial zeros
    // from Handheld 0x20). Non-zero -> zero stop always dispatches immediately.
    if (is_zero && bk.last_sent_zero) {
        return PrepareStatus::Drop;
    }

    const uint8_t q_amp_low = quantizeAmpU8(best_low);
    const uint8_t q_amp_high = quantizeAmpU8(best_high);
    const uint16_t q_freq_low = quantizeFreqU16(best_low_freq);
    const uint16_t q_freq_high = quantizeFreqU16(best_high_freq);

    bool reset_window = true;
    if (!is_zero && !bk.last_sent_zero && bk.last_push_tick != 0ULL) {
        const uint64_t elapsed = (now > bk.last_push_tick) ? (now - bk.last_push_tick) : 0ULL;
        const bool unchanged = (q_amp_low == bk.last_q_amp_low) &&
                               (q_amp_high == bk.last_q_amp_high) &&
                               (q_freq_low == bk.last_q_freq_low) &&
                               (q_freq_high == bk.last_q_freq_high);
        // Deduplicate steady non-zero rumble for < 400 ms (inside 500 ms handheld hold
        // and 1500 ms docked watchdog); idle->active, stop, and quantized changes flush immediately.
        if (unchanged && elapsed < dedup_keepalive_ticks) {
            return PrepareStatus::Drop;
        }
        const uint64_t win_elapsed = (bk.window_start_tick != 0ULL && now > bk.window_start_tick)
                                         ? (now - bk.window_start_tick)
                                         : min_push_ticks;
        reset_window = (bk.window_start_tick == 0ULL || win_elapsed >= min_push_ticks);
        const uint16_t active_win_pushed = reset_window ? 0u : bk.window_pushed_mask;
        // Bypass the 4 ms rate limit whenever a previously-zero motor band starts/stops,
        // a previously-idle handle becomes active, or a distinct handle in this bucket has not
        // yet pushed in the current 4 ms window (fixing Frame 2+ back-to-back L/R pairs).
        const bool motor_band_edge =
            (q_amp_low > 0u && bk.last_q_amp_low == 0u) ||
            (q_amp_high > 0u && bk.last_q_amp_high == 0u) ||
            (q_amp_low == 0u && bk.last_q_amp_low > 0u) ||
            (q_amp_high == 0u && bk.last_q_amp_high > 0u);
        const bool new_handle_active =
            ((bk.nonzero_mask & static_cast<uint16_t>(~bk.last_sent_nonzero_mask)) != 0u);
        const bool unpushed_handle_in_window =
            ((bk.dirty_handle_mask & static_cast<uint16_t>(~active_win_pushed)) != 0u);
        // Rate-limit continuous changing non-zero modulation to 250 Hz (4 ms) per handle,
        // keeping dirty set so deferred updates flush on the next opportunity.
        if (!reset_window && !motor_band_edge && !new_handle_active && !unpushed_handle_in_window) {
            return PrepareStatus::Defer;
        }
    }

    out_push.bucket_idx = static_cast<uint8_t>(bucket_idx);
    out_push.req.handle = chosen_handle;
    out_push.req.value.amp_low = best_low;
    out_push.req.value.freq_low = best_low_freq;
    out_push.req.value.amp_high = best_high;
    out_push.req.value.freq_high = best_high_freq;
    out_push.q_amp_low = q_amp_low;
    out_push.q_amp_high = q_amp_high;
    out_push.q_freq_low = q_freq_low;
    out_push.q_freq_high = q_freq_high;
    out_push.nonzero_mask = bk.nonzero_mask;
    out_push.dirty_handle_mask = bk.dirty_handle_mask;
    out_push.is_zero = is_zero;
    out_push.reset_window = reset_window;
    return PrepareStatus::Push;
}

bool hasPendingZeroStopLocked() noexcept {
    for (size_t b = 0; b < kMaxNpadBuckets; ++b) {
        const NpadBucketState& bk = g_buckets[b];
        if (bk.dirty && bk.nonzero_mask == 0u && !bk.last_sent_zero) {
            return true;
        }
    }
    return false;
}

void drainDirtyBucketsIpc(uint64_t now) noexcept {
    // Non-blocking trylock on g_ipc_lock ensures multi-threaded homebrew never stalls
    // on synchronous PushRumbleFloats IPC; the active holder drains newly dirtied buckets.
    int stop_passes_used = 0;
    for (int attempt = 0; ; ++attempt) {
        std::atomic_thread_fence(std::memory_order_seq_cst);
        if (!mutexTryLock(&g_ipc_lock)) {
            return;
        }

        bool ipc_failed = false;
        bool session_unavailable = false;
        const int max_passes = (attempt < 2) ? 2 : 1;
        for (int pass = 0; pass < max_passes; ++pass) {
            PendingBucketPush batch[kMaxNpadBuckets]{};
            size_t batch_count = 0;

            mutexLock(&g_state_lock);
            g_dirty_mask.store(0u, std::memory_order_release);
            for (size_t b = 0; b < kMaxNpadBuckets; ++b) {
                if (!g_buckets[b].dirty) {
                    continue;
                }
                const PrepareStatus prep = prepareBucketRumbleLocked(
                    b, g_buckets[b].fallback_handle, now, batch[batch_count]);
                if (prep == PrepareStatus::Push) {
                    g_buckets[b].dirty = false;
                    g_buckets[b].dirty_handle_mask =
                        static_cast<uint16_t>(g_buckets[b].dirty_handle_mask & ~batch[batch_count].dirty_handle_mask);
                    g_buckets[b].in_flight = true;
                    ++batch_count;
                } else if (prep == PrepareStatus::Drop) {
                    g_buckets[b].dirty = false;
                    g_buckets[b].dirty_handle_mask = 0u;
                }
                // PrepareStatus::Defer leaves g_buckets[b].dirty = true so the deferred update
                // flushes once min_push_ticks elapses.
            }
            mutexUnlock(&g_state_lock);

            if (batch_count == 0) {
                break;
            }
            if (!ensurePluginSessionIpcLocked(now)) {
                mutexLock(&g_state_lock);
                for (size_t i = 0; i < batch_count; ++i) {
                    g_buckets[batch[i].bucket_idx].in_flight = false;
                }
                mutexUnlock(&g_state_lock);
                session_unavailable = true;
                break;
            }

            size_t succeeded_count = 0;
            for (size_t i = 0; i < batch_count; ++i) {
                SfDispatchParams disp{};
                const Result rc = serviceDispatchImpl(
                    &g_plugin_session,
                    static_cast<u32>(ps5::Ps5PluginCommand::PushRumbleFloats),
                    &batch[i].req, sizeof(batch[i].req),
                    nullptr, 0,
                    disp);
                if (R_FAILED(rc)) {
                    serviceClose(&g_plugin_session);
                    g_next_retry_tick = armGetSystemTick() + armNsToTicks(kRetryBackoffNs);
                    ipc_failed = true;
                    break;
                }
                succeeded_count = i + 1;
            }

            mutexLock(&g_state_lock);
            for (size_t i = 0; i < batch_count; ++i) {
                g_buckets[batch[i].bucket_idx].in_flight = false;
            }
            for (size_t i = 0; i < succeeded_count; ++i) {
                const PendingBucketPush& p = batch[i];
                NpadBucketState& bk = g_buckets[p.bucket_idx];
                bk.last_sent_zero = p.is_zero;
                bk.last_push_tick = now;
                bk.last_sent_nonzero_mask = p.nonzero_mask;
                if (p.is_zero) {
                    bk.window_start_tick = 0ULL;
                    bk.window_pushed_mask = 0u;
                } else if (p.reset_window) {
                    bk.window_start_tick = now;
                    bk.window_pushed_mask = p.dirty_handle_mask;
                } else {
                    bk.window_pushed_mask = static_cast<uint16_t>(bk.window_pushed_mask | p.dirty_handle_mask);
                }
                bk.last_q_amp_low = p.q_amp_low;
                bk.last_q_amp_high = p.q_amp_high;
                bk.last_q_freq_low = p.q_freq_low;
                bk.last_q_freq_high = p.q_freq_high;
            }
            if (ipc_failed) {
                for (size_t b = 0; b < kMaxNpadBuckets; ++b) {
                    g_buckets[b].last_push_tick = 0;
                    g_buckets[b].window_start_tick = 0;
                    g_buckets[b].last_sent_nonzero_mask = 0u;
                    g_buckets[b].window_pushed_mask = 0u;
                }
            }
            mutexUnlock(&g_state_lock);

            if (ipc_failed || g_dirty_mask.load(std::memory_order_seq_cst) == 0u) {
                break;
            }
            now = armGetSystemTick();
        }

        mutexUnlock(&g_ipc_lock);
        std::atomic_thread_fence(std::memory_order_seq_cst);

        if (ipc_failed || session_unavailable) {
            break;
        }
        // Catch any bucket dirtied in the window between the final check and mutexUnlock(&g_ipc_lock).
        if (g_dirty_mask.load(std::memory_order_seq_cst) == 0u) {
            break;
        }
        if (attempt >= 1) {
            bool pending_stop = false;
            if (stop_passes_used < 2) {
                mutexLock(&g_state_lock);
                pending_stop = hasPendingZeroStopLocked();
                mutexUnlock(&g_state_lock);
            }
            if (!pending_stop) {
                break;
            }
            ++stop_passes_used;
        }
        now = armGetSystemTick();
    }
}

void forwardSingleRumble(uint32_t vib_handle,
                         float amp_low,
                         float freq_low,
                         float amp_high,
                         float freq_high) noexcept {
    const uint64_t now = armGetSystemTick();
    bool should_drain = false;
    mutexLock(&g_state_lock);
    if (updateSideStateLocked(vib_handle, amp_low, freq_low, amp_high, freq_high, now)) {
        const size_t b = npadBucketIndex(vib_handle);
        g_buckets[b].fallback_handle = vib_handle;
        g_buckets[b].dirty = true;
        g_dirty_mask.fetch_or(1u << b, std::memory_order_seq_cst);
        should_drain = true;
    }
    mutexUnlock(&g_state_lock);

    if (should_drain) {
        drainDirtyBucketsIpc(now);
    }
}

} // namespace

extern "C" {

__attribute__((visibility("default")))
Result hidSendVibrationValue(HidVibrationDeviceHandle handle, const ::HidVibrationValue* value) {
    if (value != nullptr) {
        forwardSingleRumble(handle.type_value,
                            value->amp_low,
                            value->freq_low,
                            value->amp_high,
                            value->freq_high);
    }

    RealSendOneFn next_fn = resolveSendOne();
    if (!next_fn) {
        return MAKERESULT(Module_Libnx, LibnxError_NotFound);
    }
    return next_fn(handle, value);
}

__attribute__((visibility("default")))
Result hidSendVibrationValues(const HidVibrationDeviceHandle* handles,
                              const ::HidVibrationValue* values,
                              s32 count) {
    if (handles != nullptr && values != nullptr && count > 0) {
        const s32 clamped = count > 32 ? 32 : count;
        const uint64_t now = armGetSystemTick();
        uint32_t touched_mask = 0;
        mutexLock(&g_state_lock);
        for (s32 i = 0; i < clamped; ++i) {
            const uint32_t h = handles[i].type_value;
            if (!updateSideStateLocked(h,
                                       values[i].amp_low,
                                       values[i].freq_low,
                                       values[i].amp_high,
                                       values[i].freq_high,
                                       now)) {
                continue;
            }
            const size_t b = npadBucketIndex(h);
            if ((touched_mask & (1u << b)) == 0u) {
                g_buckets[b].fallback_handle = h;
                g_buckets[b].dirty = true;
                touched_mask |= (1u << b);
            }
        }
        if (touched_mask != 0u) {
            g_dirty_mask.fetch_or(touched_mask, std::memory_order_seq_cst);
        }
        mutexUnlock(&g_state_lock);

        if (touched_mask != 0u) {
            drainDirtyBucketsIpc(now);
        }
    }

    RealSendManyFn next_fn = resolveSendMany();
    if (!next_fn) {
        return MAKERESULT(Module_Libnx, LibnxError_NotFound);
    }
    return next_fn(handles, values, count);
}

} // extern "C"
