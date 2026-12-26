// SPDX-License-Identifier: MIT
#include "stick_dsp.hpp"

#include "dsp_common.hpp"

namespace gamepad::dsp {

using namespace detail;

namespace {

constexpr float kMaxCenterOffset = 0.05f;
constexpr float kIdleRadius = 0.10f;   // Only a stick this close to centre can be idle
constexpr float kIdleJitter = 0.012f;  // ... and it must not be moving
constexpr float kIdleHoldSec = 0.75f;
constexpr float kIdleMeanTau = 0.25f;
constexpr float kCenterTau = 3.0f;
constexpr float kEdgeSnap = 1e-5f;       // Absorbs rounding of the radius at the outer edge
constexpr float kAntiDeadzoneRamp = 0.02f; // Fraction of travel over which anti-deadzone fades in
constexpr float kThreshSlack = 1e-6f;    // Lets "moved by exactly delta" count despite rounding

float shape(StickCurveKind kind, float exponent, float t) noexcept {
    switch (kind) {
    case StickCurveKind::Precise: return t * (0.35f + 0.65f * t * t);
    case StickCurveKind::Snappy: return t * (2.0f - t);
    case StickCurveKind::Exponential: return fm::powf(t, exponent);
    case StickCurveKind::SCurve: return t * t * (3.0f - 2.0f * t);
    case StickCurveKind::Linear: break;
    }
    return t;
}

// Removes a centre offset while keeping both ends of the axis reachable.
float recenter(float v, float c) noexcept {
    return v >= c ? (v - c) / (1.0f - c) : (v - c) / (1.0f + c);
}

} // namespace

void StickProcessor::init(const StickConfig& in) noexcept {
    const StickConfig def{};
    StickConfig c = in;
    c.inner_deadzone = sane(in.inner_deadzone, 0.0f, 0.50f, def.inner_deadzone);
    c.outer_deadzone = sane(in.outer_deadzone, 0.0f, 0.30f, def.outer_deadzone);
    c.axial_deadzone = sane(in.axial_deadzone, 0.0f, 0.30f, def.axial_deadzone);
    c.anti_deadzone = sane(in.anti_deadzone, 0.0f, 0.40f, def.anti_deadzone);
    c.curve_exponent = sane(in.curve_exponent, 0.2f, 5.0f, def.curve_exponent);
    if (static_cast<uint8_t>(in.curve) > static_cast<uint8_t>(StickCurveKind::SCurve))
        c.curve = StickCurveKind::Linear;
    cfg_ = c;
    reset();
}

void StickProcessor::reset() noexcept {
    center_[0] = center_[1] = 0.0f;
    mean_[0] = mean_[1] = 0.0f;
    idle_s_ = 0.0f;
}

void StickProcessor::trackCenter(float x, float y, float dt) noexcept {
    const bool idle = fm::hypotf(x, y) < kIdleRadius &&
                      fm::hypotf(x - mean_[0], y - mean_[1]) < kIdleJitter;
    const float a = poleAlpha(dt, kIdleMeanTau);
    mean_[0] += a * (x - mean_[0]);
    mean_[1] += a * (y - mean_[1]);
    idle_s_ = idle ? fm::minf(idle_s_ + dt, kIdleHoldSec) : 0.0f;
    if (idle_s_ < kIdleHoldSec) return;
    const float k = poleAlpha(dt, kCenterTau);
    center_[0] += k * (mean_[0] - center_[0]);
    center_[1] += k * (mean_[1] - center_[1]);
    const float r = fm::hypotf(center_[0], center_[1]);
    if (r > kMaxCenterOffset) {
        center_[0] *= kMaxCenterOffset / r;
        center_[1] *= kMaxCenterOffset / r;
    }
}

void StickProcessor::processNorm(float in_x, float in_y, float dt_s, StickOutput& out) noexcept {
    const bool ok = fm::isfinite(in_x) && fm::isfinite(in_y);
    float x = ok ? fm::clampf(in_x, -1.0f, 1.0f) : 0.0f;
    float y = ok ? fm::clampf(in_y, -1.0f, 1.0f) : 0.0f;

    if (cfg_.auto_center_drift) {
        if (ok) trackCenter(x, y, sanitizeDt(dt_s));
        x = ok ? recenter(x, center_[0]) : 0.0f;
        y = ok ? recenter(y, center_[1]) : 0.0f;
    }
    if (cfg_.invert_y) y = -y;

    out = StickOutput{};
    const float r = fm::hypotf(x, y);
    if (r <= cfg_.inner_deadzone || r < 1e-6f) return;

    float ux = x / r, uy = y / r;
    if (cfg_.axial_deadzone > 0.0f) {
        const float ax = fm::fabsf(ux), ay = fm::fabsf(uy);
        float& minor = ax < ay ? ux : uy;
        minor *= fm::smooth01(fm::minf(ax, ay) / (fm::maxf(ax, ay) * cfg_.axial_deadzone));
        const float n = fm::hypotf(ux, uy);
        ux /= n;
        uy /= n;
    }

    const float edge = 1.0f - cfg_.outer_deadzone;
    float mag = 1.0f;
    if (r < edge - kEdgeSnap) {
        const float t = fm::clamp01((r - cfg_.inner_deadzone) / (edge - cfg_.inner_deadzone));
        const float c = fm::clamp01(shape(cfg_.curve, cfg_.curve_exponent, t));
        mag = c + (1.0f - c) * cfg_.anti_deadzone * fm::smooth01(t / kAntiDeadzoneRamp);
    } else if (!cfg_.circular_clamp) {
        mag = fm::maxf(r / edge, 1.0f); // Past the rim: let the diagonal grow into the corner
    }

    out.x = fm::clampf(ux * mag, -1.0f, 1.0f);
    out.y = fm::clampf(uy * mag, -1.0f, 1.0f);
    out.ix = static_cast<int16_t>(fm::lroundf(out.x * 32767.0f));
    out.iy = static_cast<int16_t>(fm::lroundf(out.y * 32767.0f));
    out.magnitude = fm::minf(mag, 1.0f);
    out.angle_rad = mag > 0.0f ? fm::atan2f(uy, ux) : 0.0f;
}

void StickProcessor::processU8(uint8_t rx, uint8_t ry, float dt_s, StickOutput& out) noexcept {
    const auto norm = [](uint8_t v) noexcept {
        const float d = static_cast<float>(v) - 128.0f;
        return d < 0.0f ? d / 128.0f : d / 127.0f;
    };
    processNorm(norm(rx), norm(ry), dt_s, out);
}

void StickProcessor::processU16(uint16_t rx, uint16_t ry, float dt_s, StickOutput& out) noexcept {
    const auto norm = [](uint16_t v) noexcept {
        const float d = static_cast<float>(v) - 32768.0f;
        return d < 0.0f ? d / 32768.0f : d / 32767.0f;
    };
    processNorm(norm(rx), norm(ry), dt_s, out);
}

void StickProcessor::processS16(int16_t rx, int16_t ry, float dt_s, StickOutput& out) noexcept {
    const auto norm = [](int16_t v) noexcept {
        const float d = static_cast<float>(v);
        return d < 0.0f ? d / 32768.0f : d / 32767.0f;
    };
    processNorm(norm(rx), norm(ry), dt_s, out);
}

void TriggerProcessor::init(const TriggerConfig& in) noexcept {
    const TriggerConfig def{};
    TriggerConfig c = in;
    c.deadzone_low = sane(in.deadzone_low, 0.0f, 0.90f, def.deadzone_low);
    c.deadzone_high = fm::maxf(sane(in.deadzone_high, 0.0f, 1.0f, def.deadzone_high), c.deadzone_low + 0.05f);
    c.digital_press_thresh = sane(in.digital_press_thresh, 0.01f, 1.0f, def.digital_press_thresh);
    c.digital_release_thresh = fm::minf(
        sane(in.digital_release_thresh, 0.0f, 1.0f, def.digital_release_thresh), c.digital_press_thresh);
    c.rapid_actuate_delta = sane(in.rapid_actuate_delta, 0.005f, 0.9f, def.rapid_actuate_delta);
    c.rapid_release_delta = sane(in.rapid_release_delta, 0.005f, 0.9f, def.rapid_release_delta);
    c.rapid_min_floor = sane(in.rapid_min_floor, 0.0f, 0.9f, def.rapid_min_floor);
    cfg_ = c;
    reset();
}

void TriggerProcessor::reset() noexcept {
    extreme_ = 0.0f;
    pressed_ = false;
}

void TriggerProcessor::processNorm(float travel, TriggerOutput& out) noexcept {
    const float v = fm::isfinite(travel) ? fm::clamp01(travel) : 0.0f;

    if (cfg_.rapid_trigger) {
        if (pressed_) {
            extreme_ = fm::maxf(extreme_, v);
            if (v < cfg_.rapid_min_floor ||
                extreme_ - v >= cfg_.rapid_release_delta - kThreshSlack) {
                pressed_ = false;
                extreme_ = v;
            }
        } else {
            extreme_ = fm::minf(extreme_, v);
            if (v >= cfg_.rapid_min_floor &&
                v - extreme_ >= cfg_.rapid_actuate_delta - kThreshSlack) {
                pressed_ = true;
                extreme_ = v;
            }
        }
    } else {
        // Release is strictly below its threshold when both coincide, so a held value cannot toggle.
        pressed_ = pressed_ ? v > cfg_.digital_release_thresh ||
                                  v >= cfg_.digital_press_thresh
                            : v >= cfg_.digital_press_thresh;
    }

    out.analog = fm::clamp01((v - cfg_.deadzone_low) / (cfg_.deadzone_high - cfg_.deadzone_low));
    out.analog_u8 = static_cast<uint8_t>(fm::lroundf(out.analog * 255.0f));
    out.digital = pressed_;
}

void TriggerProcessor::processU8(uint8_t raw, TriggerOutput& out) noexcept {
    processNorm(static_cast<float>(raw) / 255.0f, out);
}

void TriggerProcessor::processU16(uint16_t raw, TriggerOutput& out) noexcept {
    processNorm(static_cast<float>(raw) / 65535.0f, out);
}

} // namespace gamepad::dsp
