// SPDX-License-Identifier: MIT
// Capacitive trackpad: swipe velocity with trackball inertia, two-finger scroll / pinch, radial zones and
// haptic detents.
//
// Internally positions are normalised to [-1, 1] per axis with +x right and +y up (raw y growing downwards
// is what invert_y = true, the default, describes). Distances and speeds are measured in half pad widths
// on both axes, so a diagonal swipe keeps its physical direction on a non-square pad.

#pragma once

#include "gamepad_dsp_spec.hpp"

namespace gamepad::dsp {

struct TrackpadConfig {
    float pad_width  = 1920.0f; // Raw coordinate span
    float pad_height = 1080.0f;
    bool  centered_origin = false; // Raw (0, 0) is the pad centre, e.g. +-32767 pads with a 65535 span
    bool  invert_y   = true;
    float edge_reject_margin = 0.04f; // Fraction of each dimension
    float sensitivity      = 1.0f;
    float full_scale_speed = 4.0f;  // Half pad widths per second giving vel = 1 at sensitivity 1
    bool  enable_one_euro = true;
    float min_cutoff_hz = 2.0f;
    float beta          = 0.05f; // Hz of extra cutoff per 1/1920 pad width per second
    bool  enable_trackball    = true;
    float trackball_friction  = 3.2f;  // Exponential decay rate, 1/s
    float trackball_min_speed = 0.02f; // The ball stops below this |vel|
    float haptic_tick_step    = 0.08f; // Ball travel per detent, half pad widths (0 = off)
    uint8_t radial_zones = 4u; // 4 or 8
};

struct TouchPoint {
    bool    active = false;
    uint8_t id     = 0u; // Stable while the finger stays down
    float   x      = 0.0f;
    float   y      = 0.0f;
};

struct TrackpadOutput {
    float  vel_x = 0.0f, vel_y = 0.0f;       // Within the unit circle; swipe or trackball coast
    float  scroll_x = 0.0f, scroll_y = 0.0f; // Two-finger travel this frame, half pad widths
    float  pinch_delta = 0.0f; // Relative finger distance change this frame, -1 .. 1, + = spreading
    int8_t radial_zone = -1;   // 0 = up, then clockwise; -1 = centre / no finger
    bool   haptic_tick   = false; // At least one detent was crossed this frame
    bool   coasting      = false;
    bool   edge_rejected = false; // A finger is down but ignored
};

class TrackpadEngine {
public:
    void init(const TrackpadConfig& cfg) noexcept; // Sanitises cfg, then reset()
    void reset() noexcept;
    // Uses the first two active touches. A touch with non-finite coordinates counts as lifted.
    void update(const TouchPoint* touches, size_t count, float dt_s, TrackpadOutput& out) noexcept;

    const TrackpadConfig& config() const noexcept { return cfg_; }

private:
    enum class Gesture : uint8_t { Undecided, Scroll, Pinch };

    struct Contact {
        float   x = 0.0f, y = 0.0f;           // Normalised position
        float   prev_x = 0.0f, prev_y = 0.0f; // Same, previous frame
        uint8_t id = 0u;
        bool    down     = false;
        bool    rejected = false;
        bool    fresh    = false; // First frame it counts
    };

    void trackContacts(const TouchPoint* touches, size_t count) noexcept;
    void swipe(const Contact& c, float dt) noexcept;
    void twoFinger(const Contact& a, const Contact& b, float dt, TrackpadOutput& out) noexcept;
    int8_t radialZone(const Contact& c) noexcept;

    TrackpadConfig cfg_{};
    Contact contacts_[2]{};
    float pos_f_[2]  = {0.0f, 0.0f}; // One-Euro state: position in half pad widths
    float pos_d_[2]  = {0.0f, 0.0f};
    float ball_[2]   = {0.0f, 0.0f}; // Ball velocity, 1 = full scale
    float travel_    = 0.0f;         // Distance since the last detent
    float scroll_energy_ = 0.0f;     // Recent two-finger motion of each kind
    float pinch_energy_  = 0.0f;
    uint8_t fingers_ = 0u;           // Accepted contacts in the previous frame
    int8_t  zone_    = -1;
    Gesture gesture_ = Gesture::Undecided;
    bool pos_primed_ = false;
    bool coasting_   = false;
};

} // namespace gamepad::dsp
