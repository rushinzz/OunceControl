// SPDX-License-Identifier: MIT
// Internal helpers shared by the DSP modules. Not part of the public API.

#pragma once

#include "fast_math.hpp"
#include "gamepad_dsp_spec.hpp"

namespace gamepad::dsp::detail {

// Every update() accepts any dt; outside this range the frame is processed as if it were the bound.
constexpr float kMinDtS = 0.00025f;
constexpr float kMaxDtS = 0.05f;

inline float sanitizeDt(float dt_s) noexcept { return fm::clampf(dt_s, kMinDtS, kMaxDtS); }

// Config sanitiser: non-finite values fall back to the default, everything else is clamped.
inline float sane(float v, float lo, float hi, float fallback) noexcept {
    return fm::isfinite(v) ? fm::clampf(v, lo, hi) : fallback;
}

inline float finiteOr(float v, float fallback) noexcept { return fm::isfinite(v) ? v : fallback; }

// Discrete one-pole coefficient for time constant tau.
inline float poleAlpha(float dt_s, float tau_s) noexcept {
    return tau_s > 0.0f ? 1.0f - fm::expf(-dt_s / tau_s) : 1.0f;
}

// Discrete one-pole coefficient for a cutoff frequency (One-Euro form).
inline float cutoffAlpha(float cutoff_hz, float dt_s) noexcept {
    const float w = kTwoPiF * cutoff_hz * dt_s;
    return w / (1.0f + w);
}

// One-Euro filter (Casiez et al. 2012) over an N-vector. All axes share one adaptive cutoff driven by
// the length of the derivative vector, so filtering never bends the direction of motion.
// `speed_scale` converts |dx/dt| into the units beta is expressed in.
template <size_t N>
inline void oneEuroStep(const float (&in)[N], float dt_s, float min_cutoff_hz, float beta,
                        float d_cutoff_hz, float speed_scale, float (&x)[N], float (&dx)[N],
                        bool& primed) noexcept {
    if (!primed) {
        for (size_t i = 0; i < N; ++i) {
            x[i] = in[i];
            dx[i] = 0.0f;
        }
        primed = true;
        return;
    }
    const float ad = cutoffAlpha(d_cutoff_hz, dt_s);
    double sq = 0.0;
    for (size_t i = 0; i < N; ++i) {
        // Derivative against the previous *filtered* value, as in the reference implementation: the
        // tracking error itself opens the filter, which is what keeps the onset of a flick prompt.
        dx[i] += ad * ((in[i] - x[i]) / dt_s - dx[i]);
        sq += static_cast<double>(dx[i]) * static_cast<double>(dx[i]);
    }
    const float speed = static_cast<float>(fm::sqrtPositive(sq)) * speed_scale;
    const float a = cutoffAlpha(min_cutoff_hz + beta * speed, dt_s);
    for (size_t i = 0; i < N; ++i) x[i] += a * (in[i] - x[i]);
}

} // namespace gamepad::dsp::detail
