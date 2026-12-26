// SPDX-License-Identifier: MIT
// Analog stick (scaled radial deadzone, response curves) and trigger (hysteresis / rapid trigger) DSP.

#pragma once

#include "gamepad_dsp_spec.hpp"

namespace gamepad::dsp {

struct StickConfig {
    float inner_deadzone = 0.08f; // 0 .. 0.50, radial
    float outer_deadzone = 0.03f; // 0 .. 0.30, full output from radius 1 - outer_deadzone
    float axial_deadzone = 0.0f;  // 0 .. 0.30, snaps towards an axis when the minor/major ratio is below it
    float anti_deadzone  = 0.0f;  // 0 .. 0.40, output radius just past the inner deadzone
    StickCurveKind curve = StickCurveKind::Linear;
    float curve_exponent = 1.5f;  // Exponential only, 0.2 .. 5
    bool  circular_clamp = true;  // false lets the output reach the corners of the unit square
    bool  invert_y       = false;
    bool  auto_center_drift = false; // Slow idle centre tracking, offset limited to 0.05
};

struct StickOutput {
    float   x = 0.0f, y = 0.0f;   // -1 .. 1
    int16_t ix = 0, iy = 0;       // -32767 .. 32767
    float   magnitude = 0.0f;     // 0 .. 1
    float   angle_rad = 0.0f;     // atan2(y, x), 0 when centred
};

class StickProcessor {
public:
    void init(const StickConfig& cfg) noexcept; // Sanitises cfg, then reset()
    void reset() noexcept;                      // Clears the learned centre

    // Non-finite input reads as centred. The integer variants only normalise: the raw centre codes
    // (128, 32768, 0) give 0 and both end codes give exactly -1 / +1. No implicit y flip.
    void processNorm(float x, float y, float dt_s, StickOutput& out) noexcept;
    void processU8(uint8_t rx, uint8_t ry, float dt_s, StickOutput& out) noexcept;
    void processU16(uint16_t rx, uint16_t ry, float dt_s, StickOutput& out) noexcept;
    void processS16(int16_t rx, int16_t ry, float dt_s, StickOutput& out) noexcept;

    const StickConfig& config() const noexcept { return cfg_; }

private:
    void trackCenter(float x, float y, float dt) noexcept;

    StickConfig cfg_{};
    float center_[2] = {0.0f, 0.0f};
    float mean_[2]   = {0.0f, 0.0f};
    float idle_s_    = 0.0f;
};

struct TriggerConfig {
    float deadzone_low  = 0.04f;
    float deadzone_high = 0.96f;
    // Schmitt thresholds, on physical travel (before deadzone rescaling).
    float digital_press_thresh   = 0.35f;
    float digital_release_thresh = 0.25f;
    // Rapid trigger: press after moving down rapid_actuate_delta from the highest point, release after
    // moving up rapid_release_delta from the deepest point. Always released below rapid_min_floor.
    bool  rapid_trigger       = false;
    float rapid_actuate_delta = 0.08f;
    float rapid_release_delta = 0.08f;
    float rapid_min_floor     = 0.06f;
};

struct TriggerOutput {
    float   analog    = 0.0f; // 0 .. 1
    uint8_t analog_u8 = 0u;   // 0 .. 255
    bool    digital   = false;
};

class TriggerProcessor {
public:
    void init(const TriggerConfig& cfg) noexcept;
    void reset() noexcept;
    void processNorm(float travel, TriggerOutput& out) noexcept; // Non-finite input reads as released
    void processU8(uint8_t raw, TriggerOutput& out) noexcept;
    void processU16(uint16_t raw, TriggerOutput& out) noexcept;

    const TriggerConfig& config() const noexcept { return cfg_; }

private:
    TriggerConfig cfg_{};
    float extreme_ = 0.0f; // Deepest point while pressed, highest while released
    bool  pressed_ = false;
};

} // namespace gamepad::dsp
