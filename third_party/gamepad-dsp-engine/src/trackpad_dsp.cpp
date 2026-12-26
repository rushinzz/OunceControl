// SPDX-License-Identifier: MIT
#include "trackpad_dsp.hpp"

#include "dsp_common.hpp"

namespace gamepad::dsp {

using namespace detail;

namespace {

constexpr float kFilterUnitsPerHalfWidth = 960.0f; // beta is tuned against a 1920-wide pad
constexpr float kDerivCutoffHz = 1.0f;
constexpr float kEdgeReleaseSlack = 0.01f; // How far past the margin a rejected finger must drag in
constexpr float kZoneEnterRadius = 0.30f;
constexpr float kZoneExitRadius = 0.22f;
constexpr float kZoneHysteresisRad = 10.0f * kDegToRadF;
constexpr float kGestureSlop = 0.02f; // Travel before a two-finger gesture is classified
constexpr float kGestureMemoryTau = 0.15f;
constexpr float kGestureSwitchRatio = 2.5f;
constexpr float kMinPinchSpan = 0.1f;

} // namespace

void TrackpadEngine::init(const TrackpadConfig& in) noexcept {
    const TrackpadConfig def{};
    TrackpadConfig c = in;
    c.pad_width = sane(in.pad_width, 1.0f, 1e6f, def.pad_width);
    c.pad_height = sane(in.pad_height, 1.0f, 1e6f, def.pad_height);
    c.edge_reject_margin = sane(in.edge_reject_margin, 0.0f, 0.30f, def.edge_reject_margin);
    c.sensitivity = sane(in.sensitivity, 0.05f, 10.0f, def.sensitivity);
    c.full_scale_speed = sane(in.full_scale_speed, 0.1f, 100.0f, def.full_scale_speed);
    c.min_cutoff_hz = sane(in.min_cutoff_hz, 0.01f, 1000.0f, def.min_cutoff_hz);
    c.beta = sane(in.beta, 0.0f, 100.0f, def.beta);
    c.trackball_friction = sane(in.trackball_friction, 0.05f, 100.0f, def.trackball_friction);
    c.trackball_min_speed = sane(in.trackball_min_speed, 0.001f, 1.0f, def.trackball_min_speed);
    c.haptic_tick_step = sane(in.haptic_tick_step, 0.0f, 10.0f, def.haptic_tick_step);
    if (c.haptic_tick_step < 0.001f) c.haptic_tick_step = 0.0f;
    c.radial_zones = in.radial_zones >= 6u ? 8u : 4u;
    cfg_ = c;
    reset();
}

void TrackpadEngine::reset() noexcept {
    const TrackpadConfig keep = cfg_;
    *this = TrackpadEngine{};
    cfg_ = keep;
}

void TrackpadEngine::trackContacts(const TouchPoint* touches, size_t count) noexcept {
    const TouchPoint* found[2] = {nullptr, nullptr};
    size_t n = 0u;
    for (size_t i = 0; touches != nullptr && i < count && n < 2u; ++i)
        if (touches[i].active && fm::isfinite(touches[i].x) && fm::isfinite(touches[i].y))
            found[n++] = &touches[i];

    // Keep each finger in its slot for as long as it stays down.
    const TouchPoint* slot[2] = {nullptr, nullptr};
    for (size_t s = 0; s < 2u; ++s) {
        if (!contacts_[s].down) continue;
        for (const TouchPoint*& t : found) {
            if (t != nullptr && t->id == contacts_[s].id) {
                slot[s] = t;
                t = nullptr;
                break;
            }
        }
    }
    bool is_new[2] = {false, false};
    for (const TouchPoint* t : found) {
        if (t == nullptr) continue;
        const size_t s = slot[0] == nullptr ? 0u : 1u;
        slot[s] = t;
        is_new[s] = true;
    }

    const float margin = 2.0f * cfg_.edge_reject_margin; // In normalised units
    for (size_t s = 0; s < 2u; ++s) {
        Contact& c = contacts_[s];
        if (slot[s] == nullptr) {
            c = Contact{};
            continue;
        }
        const float origin = cfg_.centered_origin ? 0.0f : 1.0f;
        const float x = fm::clampf(2.0f * slot[s]->x / cfg_.pad_width - origin, -1.0f, 1.0f);
        const float raw_y = fm::clampf(2.0f * slot[s]->y / cfg_.pad_height - origin, -1.0f, 1.0f);
        const float y = cfg_.invert_y ? -raw_y : raw_y;
        const float edge = 1.0f - fm::maxf(fm::fabsf(x), fm::fabsf(y)); // Distance to the nearest border

        c.fresh = false;
        if (is_new[s]) {
            c.down = true;
            c.id = slot[s]->id;
            c.rejected = edge < margin;
            c.fresh = !c.rejected;
        } else if (c.rejected && edge >= margin + 2.0f * kEdgeReleaseSlack) {
            c.rejected = false; // Dragged in: starts counting from here
            c.fresh = true;
        }
        c.prev_x = c.fresh ? x : c.x;
        c.prev_y = c.fresh ? y : c.y;
        c.x = x;
        c.y = y;
    }
}

void TrackpadEngine::swipe(const Contact& c, float dt) noexcept {
    const float pos[2] = {c.x, c.y * (cfg_.pad_height / cfg_.pad_width)};
    if (!pos_primed_) {
        ball_[0] = ball_[1] = 0.0f;
        pos_f_[0] = pos[0];
        pos_f_[1] = pos[1];
        pos_d_[0] = pos_d_[1] = 0.0f;
        pos_primed_ = true;
        return;
    }
    const float before[2] = {pos_f_[0], pos_f_[1]};
    if (cfg_.enable_one_euro) {
        oneEuroStep(pos, dt, cfg_.min_cutoff_hz, cfg_.beta, kDerivCutoffHz, kFilterUnitsPerHalfWidth, pos_f_,
                    pos_d_, pos_primed_);
    } else {
        pos_f_[0] = pos[0];
        pos_f_[1] = pos[1];
    }
    const float k = cfg_.sensitivity / (cfg_.full_scale_speed * dt);
    ball_[0] = (pos_f_[0] - before[0]) * k;
    ball_[1] = (pos_f_[1] - before[1]) * k;
    // Saturate the vector, not the axes: a fast diagonal keeps its direction.
    const float speed = fm::hypotf(ball_[0], ball_[1]);
    if (speed > 1.0f) {
        ball_[0] /= speed;
        ball_[1] /= speed;
    }
}

void TrackpadEngine::twoFinger(const Contact& a, const Contact& b, float dt, TrackpadOutput& out) noexcept {
    const float aspect = cfg_.pad_height / cfg_.pad_width;
    const float sx = 0.5f * ((a.x - a.prev_x) + (b.x - b.prev_x));
    const float sy = 0.5f * ((a.y - a.prev_y) + (b.y - b.prev_y)) * aspect;
    const float span = fm::hypotf(a.x - b.x, (a.y - b.y) * aspect);
    const float prev_span = fm::hypotf(a.prev_x - b.prev_x, (a.prev_y - b.prev_y) * aspect);
    const float spread = span - prev_span;

    // Classify by which kind of motion dominates lately, so a scroll never leaks pinch and vice versa.
    const float keep = 1.0f - poleAlpha(dt, kGestureMemoryTau);
    scroll_energy_ = scroll_energy_ * keep + fm::hypotf(sx, sy);
    pinch_energy_ = pinch_energy_ * keep + 0.5f * fm::fabsf(spread);
    if (gesture_ != Gesture::Pinch && pinch_energy_ > kGestureSlop &&
        pinch_energy_ > scroll_energy_ * (gesture_ == Gesture::Scroll ? kGestureSwitchRatio : 1.0f)) {
        gesture_ = Gesture::Pinch;
    } else if (gesture_ != Gesture::Scroll && scroll_energy_ > kGestureSlop &&
               scroll_energy_ > pinch_energy_ * (gesture_ == Gesture::Pinch ? kGestureSwitchRatio : 1.0f)) {
        gesture_ = Gesture::Scroll;
    }

    if (gesture_ == Gesture::Scroll) {
        out.scroll_x = sx * cfg_.sensitivity;
        out.scroll_y = sy * cfg_.sensitivity;
    } else if (gesture_ == Gesture::Pinch) {
        out.pinch_delta = fm::clampf(spread / fm::maxf(prev_span, kMinPinchSpan), -1.0f, 1.0f);
    }
}

int8_t TrackpadEngine::radialZone(const Contact& c) noexcept {
    const float r = fm::hypotf(c.x, c.y);
    if (r < (zone_ >= 0 ? kZoneExitRadius : kZoneEnterRadius)) return -1;
    const float width = kTwoPiF / static_cast<float>(cfg_.radial_zones);
    float angle = fm::atan2f(c.x, c.y); // Clockwise from up
    if (zone_ >= 0) {
        float off = angle - static_cast<float>(zone_) * width;
        if (off > kPiF) off -= kTwoPiF;
        if (off < -kPiF) off += kTwoPiF;
        if (fm::fabsf(off) <= 0.5f * width + kZoneHysteresisRad) return zone_;
    }
    if (angle < 0.0f) angle += kTwoPiF;
    const int32_t zone = fm::lroundf(angle / width);
    return static_cast<int8_t>(zone % static_cast<int32_t>(cfg_.radial_zones));
}

void TrackpadEngine::update(const TouchPoint* touches, size_t count, float dt_s,
                            TrackpadOutput& out) noexcept {
    const float dt = sanitizeDt(dt_s);
    out = TrackpadOutput{};
    trackContacts(touches, count);

    const Contact* live[2] = {nullptr, nullptr};
    uint8_t fingers = 0u;
    for (const Contact& c : contacts_) {
        if (c.down && c.rejected) out.edge_rejected = true;
        if (c.down && !c.rejected) live[fingers++] = &c;
    }

    if (fingers > 0u) coasting_ = false; // Any accepted touch grabs the ball
    if (fingers != 1u || fingers_ != 1u || live[0]->fresh) pos_primed_ = false; // Never bridge two fingers

    if (fingers == 1u) {
        swipe(*live[0], dt);
        zone_ = radialZone(*live[0]);
    } else {
        zone_ = -1;
        if (fingers == 2u) {
            ball_[0] = ball_[1] = 0.0f;
            if (fingers_ != 2u || live[0]->fresh || live[1]->fresh) {
                gesture_ = Gesture::Undecided;
                scroll_energy_ = pinch_energy_ = 0.0f;
            }
            twoFinger(*live[0], *live[1], dt, out);
        } else {
            if (fingers_ == 1u) coasting_ = cfg_.enable_trackball; // Lift-off: keep the last velocity
            if (coasting_) {
                const float k = fm::expf(-cfg_.trackball_friction * dt);
                ball_[0] *= k;
                ball_[1] *= k;
                if (fm::hypotf(ball_[0], ball_[1]) < cfg_.trackball_min_speed) coasting_ = false;
            }
            if (!coasting_) ball_[0] = ball_[1] = 0.0f;
        }
    }
    fingers_ = fingers;

    if (cfg_.haptic_tick_step > 0.0f) {
        travel_ += fm::hypotf(ball_[0], ball_[1]) * cfg_.full_scale_speed * dt;
        if (travel_ >= cfg_.haptic_tick_step) {
            const float steps = static_cast<float>(static_cast<int32_t>(travel_ / cfg_.haptic_tick_step));
            travel_ = fm::maxf(travel_ - steps * cfg_.haptic_tick_step, 0.0f);
            out.haptic_tick = true;
        }
    }

    out.vel_x = ball_[0];
    out.vel_y = ball_[1];
    out.radial_zone = zone_;
    out.coasting = coasting_;
}

} // namespace gamepad::dsp
