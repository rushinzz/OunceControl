// SPDX-License-Identifier: MIT
#include "haptics_dsp.hpp"

#include "dsp_common.hpp"

namespace gamepad::dsp {

using namespace detail;

namespace {

constexpr float kSilence = 0.012f;      // Envelopes below this snap to zero
constexpr float kFloorKnee = 0.06f;     // Drive over which the ERM minimum fades in
constexpr float kKickMinDrive = 0.05f;  // Weakest target worth kicking
constexpr float kKickMinShare = 0.30f;  // ... and only motors that carry a real share of the signal
constexpr float kTriggerHz = 200.0f;
constexpr float kTransientTau = 0.015f;
constexpr float kTransientMin = 0.08f;
constexpr float kTransientGain = 0.6f;

float unitOrZero(float v) noexcept { return fm::isfinite(v) ? fm::clamp01(v) : 0.0f; }

// 4th-order low/high split: share of a tone at f that belongs below fc.
float lowShare(float f, float fc) noexcept {
    const float r = f / fc, r2 = r * r;
    return 1.0f / (1.0f + r2 * r2);
}

float follow(float env, float target, float attack, float release) noexcept {
    env += (target > env ? attack : release) * (target - env);
    return (target <= 0.0f && env < kSilence) ? 0.0f : env;
}

uint8_t quantize(float v, float full) noexcept {
    return static_cast<uint8_t>(fm::lroundf(fm::clamp01(v) * full));
}

} // namespace

void HapticsEngine::init(const HapticsConfig& in) noexcept {
    const HapticsConfig def{};
    HapticsConfig c = in;
    if (static_cast<uint8_t>(in.actuator) > static_cast<uint8_t>(ActuatorKind::LinearResonant))
        c.actuator = ActuatorKind::DualErm;
    c.strength = sane(in.strength, 0.0f, 1.0f, def.strength);
    c.perceptual_gamma = sane(in.perceptual_gamma, 0.2f, 3.0f, def.perceptual_gamma);
    c.crossover_hz = sane(in.crossover_hz, 40.0f, 1000.0f, def.crossover_hz);
    c.erm_min_drive = sane(in.erm_min_drive, 0.0f, 0.5f, def.erm_min_drive);
    c.erm_kick_boost = sane(in.erm_kick_boost, 0.0f, 1.0f, def.erm_kick_boost);
    c.erm_kick_duration_s = sane(in.erm_kick_duration_s, 0.0f, 0.1f, def.erm_kick_duration_s);
    c.attack_tau_s = sane(in.attack_tau_s, 0.0f, 0.5f, def.attack_tau_s);
    c.release_tau_s = sane(in.release_tau_s, 0.0f, 0.5f, def.release_tau_s);
    c.trigger_hf_gain = sane(in.trigger_hf_gain, 0.0f, 1.0f, def.trigger_hf_gain);
    cfg_ = c;
    reset();
}

void HapticsEngine::reset() noexcept {
    const HapticsConfig keep = cfg_;
    *this = HapticsEngine{};
    cfg_ = keep;
}

void HapticsEngine::update(const VibrationCommand& cmd, float dt_s, HapticsOutput& out) noexcept {
    const float dt = sanitizeDt(dt_s);
    const float attack = poleAlpha(dt, cfg_.attack_tau_s);
    const float release = poleAlpha(dt, cfg_.release_tau_s);
    const bool erm =
        cfg_.actuator == ActuatorKind::DualErm || cfg_.actuator == ActuatorKind::XboxFourMotor;

    // Perceptual loudness per command band.
    const float amp[2] = {unitOrZero(cmd.amp_low), unitOrZero(cmd.amp_high)};
    const float hz[2] = {cmd.freq_low_hz, cmd.freq_high_hz};
    float loud[2];
    for (size_t b = 0; b < 2u; ++b) {
        loud[b] = amp[b] > 0.0f ? cfg_.strength * fm::powf(amp[b], cfg_.perceptual_gamma) : 0.0f;
        if (loud[b] > 0.0f) freq_[b] = sane(hz[b], 20.0f, 1280.0f, b == 0u ? 160.0f : 320.0f);
        band_[b] = follow(band_[b], loud[b], attack, release);
    }

    // Route each band by its frequency, not by its name.
    const float low[2] = {lowShare(freq_[0], cfg_.crossover_hz), lowShare(freq_[1], cfg_.crossover_hz)};
    const float target[2] = {
        fm::minf(fm::hypotf(loud[0] * low[0], loud[1] * low[1]), 1.0f),
        fm::minf(fm::hypotf(loud[0] * (1.0f - low[0]), loud[1] * (1.0f - low[1])), 1.0f)};
    const float strongest = fm::maxf(target[0], target[1]);

    float motor[2];
    bool kicking = false;
    for (size_t m = 0; m < 2u; ++m) {
        drive_[m] = follow(drive_[m], target[m], attack, release);
        const float d = drive_[m];
        if (!erm) {
            motor[m] = d;
            continue;
        }
        // An ERM does not turn below its breakaway drive: lift the usable range above it. Fading the
        // offset in keeps crossover leakage from being promoted to a real rumble.
        motor[m] = d + (1.0f - d) * cfg_.erm_min_drive * fm::smooth01(d / kFloorKnee);

        if (target[m] <= 0.0f) {
            kick_left_s_[m] = 0.0f;
            if (d < kKickMinDrive) spinning_[m] = false;
        } else if (!spinning_[m] && target[m] >= kKickMinDrive &&
                   target[m] >= kKickMinShare * strongest) {
            spinning_[m] = true;
            kick_left_s_[m] = cfg_.erm_kick_duration_s;
            kick_gain_[m] = cfg_.erm_kick_boost * (0.4f + 0.6f * target[m]);
        }
        if (kick_left_s_[m] > 0.0f) {
            motor[m] = fm::minf(motor[m] + kick_gain_[m] * kick_left_s_[m] / cfg_.erm_kick_duration_s, 1.0f);
            kick_left_s_[m] = fm::maxf(kick_left_s_[m] - dt, 0.0f);
            kicking = true;
        }
    }

    // Impulse triggers: high-frequency texture plus a short click on every sharp rise.
    const float hf_share[2] = {1.0f - lowShare(freq_[0], kTriggerHz), 1.0f - lowShare(freq_[1], kTriggerHz)};
    const float hf_target = fm::minf(fm::hypotf(loud[0] * hf_share[0], loud[1] * hf_share[1]), 1.0f);
    hf_ = follow(hf_, hf_target, attack, release);
    const float loudness = fm::minf(fm::hypotf(loud[0], loud[1]), 1.0f);
    transient_ *= 1.0f - poleAlpha(dt, kTransientTau);
    if (transient_ < kSilence) transient_ = 0.0f;
    const float rise = loudness - last_loudness_;
    if (rise > kTransientMin) transient_ = fm::maxf(transient_, kTransientGain * rise);
    last_loudness_ = loudness;
    const float trigger = cfg_.trigger_hf_gain * fm::minf(hf_ + transient_, 1.0f);

    out = HapticsOutput{};
    out.dual_motor.left_heavy = quantize(motor[0], 255.0f);
    out.dual_motor.right_light = quantize(motor[1], 255.0f);
    out.xbox_four.left_grip = quantize(motor[0], 100.0f);
    out.xbox_four.right_grip = quantize(motor[1], 100.0f);
    out.xbox_four.left_trigger = out.xbox_four.right_trigger = quantize(trigger, 100.0f);

    // LRA pulse trains. The fractional pulse count is carried between frames so that the average rate is
    // exact even when a frame is shorter than one period.
    uint16_t period[2] = {0u, 0u}, duty[2] = {0u, 0u}, count[2] = {0u, 0u};
    for (size_t b = 0; b < 2u; ++b) {
        if (band_[b] <= 0.0f) {
            phase_[b] = 1.0f; // The next onset starts with a pulse immediately
            continue;
        }
        const float f = fm::clampf(freq_[b], 40.0f, 600.0f);
        const float period_us = 1e6f / f;
        period[b] = static_cast<uint16_t>(fm::lroundf(period_us));
        const uint16_t half = static_cast<uint16_t>(period[b] / 2u);
        const int32_t want = fm::lroundf(band_[b] * 0.5f * period_us);
        duty[b] = static_cast<uint16_t>(want < half ? want : half);
        phase_[b] += f * dt;
        const int32_t n = static_cast<int32_t>(phase_[b]);
        phase_[b] -= static_cast<float>(n);
        count[b] = static_cast<uint16_t>(n);
    }
    out.lra_pulse.left_period_us = period[0];
    out.lra_pulse.left_duty_us = duty[0];
    out.lra_pulse.left_count = count[0];
    out.lra_pulse.right_period_us = period[1];
    out.lra_pulse.right_duty_us = duty[1];
    out.lra_pulse.right_count = count[1];

    out.perceived_energy = fm::minf(fm::hypotf(drive_[0], drive_[1]), 1.0f);
    out.kick_active = kicking;
}

// ---------------------------------------------------------------------------------------------
// Adaptive triggers
// ---------------------------------------------------------------------------------------------

namespace {

enum Opcode : uint8_t {
    kOpResistance = 0x01u,
    kOpSection = 0x02u,
    kOpOff = 0x05u,
    kOpVibration = 0x06u,
    kOpBow = 0x22u,
    kOpGallop = 0x23u,
};

// 0x02 positions: the firmware's own range-checked variant (0x12) requires start >= 0x10 and a section of
// at most 100 counts; the unchecked one is kept inside the same envelope.
constexpr int32_t kSectionMinStart = 0x10;
constexpr int32_t kSectionMaxSpan = 100;
constexpr int32_t kWeaponMinSpan = 16;
constexpr int32_t kClickSpan = 24;
constexpr float kMaxGallopHz = 40.0f; // The beat pattern is not discernible above this

constexpr float kRecoilOn = 0.06f;
constexpr float kRecoilOff = 0.03f;
constexpr float kRecoilHoldSec = 0.03f; // Silence needed before switching off
constexpr float kRecoilMaxAmp = 63.0f;
constexpr float kRecoilMinHz = 10.0f;
constexpr float kRecoilMaxHz = 200.0f;
constexpr int32_t kRecoilAmpStep = 3;
constexpr int32_t kRecoilHzStep = 4;

int32_t position(float v, float fallback, float full) noexcept {
    return fm::lroundf(sane(v, 0.0f, 1.0f, fallback) * full);
}

int32_t clampInt(int32_t v, int32_t lo, int32_t hi) noexcept { return v < lo ? lo : (v > hi ? hi : v); }
int32_t distance(int32_t a, int32_t b) noexcept { return a < b ? b - a : a - b; }

// Zone mask of effects working on ten zones: one bit each for the first and last zone.
void putZones(const AdaptiveTriggerParams& p, int32_t last, uint8_t* out) noexcept {
    const int32_t start = clampInt(position(p.start, 0.25f, 9.0f), 0, last - 1);
    const int32_t end = clampInt(position(p.end, 0.60f, 9.0f), start + 1, last);
    const uint32_t mask = (1u << start) | (1u << end);
    out[1] = static_cast<uint8_t>(mask & 0xFFu);
    out[2] = static_cast<uint8_t>(mask >> 8);
}

// Smoothly follows the live rumble. Encoded values only move when they differ noticeably from what is
// playing, and switching off takes sustained silence, so the trigger never chatters.
void encodeRecoil(float start, float strength, const VibrationCommand& live, float dt,
                  AdaptiveTriggerState& st, uint8_t* out) noexcept {
    const float lo = unitOrZero(live.amp_low), hi = unitOrZero(live.amp_high);
    const float level = strength * fm::maxf(lo, hi);

    if (level >= kRecoilOff) {
        st.quiet_s = 0.0f;
    } else {
        st.quiet_s = fm::minf(finiteOr(st.quiet_s, 0.0f) + dt, 1.0f);
        if (st.quiet_s >= kRecoilHoldSec) st = AdaptiveTriggerState{};
    }
    if (level >= kRecoilOff && (st.vibrating || level >= kRecoilOn)) {
        const bool low_leads = lo >= hi;
        const float hz = sane(low_leads ? live.freq_low_hz : live.freq_high_hz, kRecoilMinHz, kRecoilMaxHz,
                              low_leads ? 160.0f : kRecoilMaxHz);
        const int32_t amp = clampInt(fm::lroundf(level * kRecoilMaxAmp), 1, 63);
        const int32_t freq = fm::lroundf(hz);
        if (!st.vibrating || distance(amp, st.amplitude) >= kRecoilAmpStep)
            st.amplitude = static_cast<uint8_t>(amp);
        if (!st.vibrating || distance(freq, st.frequency) >= kRecoilHzStep)
            st.frequency = static_cast<uint8_t>(freq);
        st.vibrating = true;
    }
    if (!st.vibrating) return;
    out[0] = kOpVibration;
    out[1] = static_cast<uint8_t>(clampInt(st.frequency, 1, 200));
    out[2] = static_cast<uint8_t>(clampInt(st.amplitude, 1, 63));
    out[3] = static_cast<uint8_t>(position(start, 0.25f, 255.0f));
}

} // namespace

Status encodeAdaptiveTriggerEffect(const AdaptiveTriggerParams& p, const VibrationCommand& live, float dt_s,
                                   AdaptiveTriggerState& state,
                                   uint8_t (&out)[kAdaptiveTriggerBlockSize]) noexcept {
    for (uint8_t& b : out) b = 0u;
    out[0] = kOpOff;
    if (p.mode != AdaptiveTriggerMode::HapticSyncedRecoil) state = AdaptiveTriggerState{};
    if (static_cast<uint8_t>(p.mode) > static_cast<uint8_t>(AdaptiveTriggerMode::HapticSyncedRecoil))
        return Status::InvalidArg;

    const float strength = unitOrZero(p.strength);
    const int32_t force = fm::lroundf(strength * 255.0f);
    if (force == 0) {
        state = AdaptiveTriggerState{};
        return Status::Ok;
    }
    const auto level8 = [](float v) noexcept { return clampInt(fm::lroundf(v * 8.0f), 1, 8) - 1; };

    switch (p.mode) {
    case AdaptiveTriggerMode::Off: break;
    case AdaptiveTriggerMode::ContinuousResistance:
        out[0] = kOpResistance;
        out[1] = static_cast<uint8_t>(position(p.start, 0.25f, 255.0f));
        out[2] = static_cast<uint8_t>(force);
        break;
    case AdaptiveTriggerMode::SectionClick:
    case AdaptiveTriggerMode::WeaponTwoStage: {
        const bool click = p.mode == AdaptiveTriggerMode::SectionClick;
        const int32_t min_span = click ? kClickSpan : kWeaponMinSpan;
        const int32_t start = clampInt(position(p.start, 0.25f, 255.0f), kSectionMinStart, 255 - min_span);
        const int32_t end =
            click ? start + kClickSpan
                  : clampInt(position(p.end, 0.60f, 255.0f), start + min_span,
                             clampInt(start + kSectionMaxSpan, 0, 255));
        out[0] = kOpSection;
        out[1] = static_cast<uint8_t>(start);
        out[2] = static_cast<uint8_t>(end);
        out[3] = static_cast<uint8_t>(force);
        break;
    }
    case AdaptiveTriggerMode::BowTension: {
        const float snap = unitOrZero(p.snap);
        out[0] = kOpBow;
        putZones(p, 8, out);
        out[3] = static_cast<uint8_t>(level8(strength) | (level8(snap) << 3));
        break;
    }
    case AdaptiveTriggerMode::MachineVibration:
        out[0] = kOpGallop;
        putZones(p, 9, out);
        out[3] = static_cast<uint8_t>(4u | (0u << 3)); // Beats at 0/8 and 4/8 of the cycle: even spacing
        out[4] = static_cast<uint8_t>(fm::lroundf(sane(p.frequency_hz, 1.0f, kMaxGallopHz, 12.0f)));
        break;
    case AdaptiveTriggerMode::HapticSyncedRecoil:
        encodeRecoil(p.start, strength, live, sanitizeDt(dt_s), state, out);
        break;
    }
    return Status::Ok;
}

Status encodeAdaptiveTriggerEffect(const AdaptiveTriggerParams& p,
                                   uint8_t (&out)[kAdaptiveTriggerBlockSize]) noexcept {
    AdaptiveTriggerState state{};
    return encodeAdaptiveTriggerEffect(p, VibrationCommand{}, 0.0f, state, out);
}

} // namespace gamepad::dsp
