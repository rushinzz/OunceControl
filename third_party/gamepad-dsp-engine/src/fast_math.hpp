// SPDX-License-Identifier: MIT
// Self-contained single-precision math for freestanding AArch64 (no libm, no errno, no tables in
// .data). Every function is total: NaN, Inf, signed zero and subnormal inputs follow IEEE-754 / C Annex F.
//
// Kernels run in double where that buys accuracy without a second table: the target has a hardware
// double FPU, so this costs no library calls.

#pragma once

#include <cstddef>
#include <cstdint>

namespace gamepad::dsp::fm {

constexpr double kPiD     = 3.14159265358979323846;
constexpr double kHalfPiD = 1.57079632679489661923;
constexpr double kLn2D    = 0.69314718055994530942;

inline uint32_t bitsOf(float v) noexcept { return __builtin_bit_cast(uint32_t, v); }
inline float    floatOf(uint32_t b) noexcept { return __builtin_bit_cast(float, b); }

inline float infinity() noexcept { return floatOf(0x7F800000u); }
inline float quietNan() noexcept { return floatOf(0x7FC00000u); }

// Bit tests, so they stay correct even if a consumer builds with -ffast-math.
inline bool isnan(float v) noexcept { return (bitsOf(v) & 0x7FFFFFFFu) > 0x7F800000u; }
inline bool isinf(float v) noexcept { return (bitsOf(v) & 0x7FFFFFFFu) == 0x7F800000u; }
inline bool isfinite(float v) noexcept { return (bitsOf(v) & 0x7F800000u) != 0x7F800000u; }
inline bool signbit(float v) noexcept { return (bitsOf(v) >> 31) != 0u; }

inline float fabsf(float v) noexcept { return floatOf(bitsOf(v) & 0x7FFFFFFFu); }
inline float copysignf(float mag, float sgn) noexcept {
    return floatOf((bitsOf(mag) & 0x7FFFFFFFu) | (bitsOf(sgn) & 0x80000000u));
}

inline float minf(float a, float b) noexcept { return a < b ? a : b; }
inline float maxf(float a, float b) noexcept { return a > b ? a : b; }

// NaN maps to lo, so a clamped value is always inside [lo, hi].
inline float clampf(float v, float lo, float hi) noexcept {
    return v > lo ? (v < hi ? v : hi) : lo;
}
inline float clamp01(float v) noexcept { return clampf(v, 0.0f, 1.0f); }

// Hermite smoothstep of an already-normalised argument.
inline float smooth01(float t) noexcept {
    const float c = clamp01(t);
    return c * c * (3.0f - 2.0f * c);
}

// ---------------------------------------------------------------------------------------------
// Square root
// ---------------------------------------------------------------------------------------------

// Newton-Raphson for a positive, finite, normal double (portable fallback; also unit-tested).
inline double sqrtNewton(double v) noexcept {
    const uint64_t bits = __builtin_bit_cast(uint64_t, v);
    double y = __builtin_bit_cast(double, (bits >> 1) + 0x1FF8000000000000ull); // within ~6 %
    for (int i = 0; i < 4; ++i) y = 0.5 * (y + v / y);
    return y;
}

// GCC expands __builtin_sqrtf to FSQRT *plus* an errno-setting call to sqrtf unless -fno-math-errno is
// given. The library must link without libm under the stock flags, so issue the instruction directly.
inline float sqrtf(float v) noexcept {
#if defined(__aarch64__)
    float r;
    __asm__("fsqrt %s0, %s1" : "=w"(r) : "w"(v));
    return r;
#else
    if (v == 0.0f || isnan(v)) return v;
    if (v < 0.0f) return quietNan();
    if (isinf(v)) return v;
    return static_cast<float>(sqrtNewton(static_cast<double>(v)));
#endif
}

// Caller guarantees v >= 0 and finite.
inline double sqrtPositive(double v) noexcept {
#if defined(__aarch64__)
    double r;
    __asm__("fsqrt %d0, %d1" : "=w"(r) : "w"(v));
    return r;
#else
    return v > 0.0 ? sqrtNewton(v) : 0.0;
#endif
}

// The squares are formed in double, so no float input can overflow or underflow them.
inline float hypotf(float x, float y) noexcept {
    if (isinf(x) || isinf(y)) return infinity();
    if (isnan(x) || isnan(y)) return quietNan();
    const double dx = static_cast<double>(x), dy = static_cast<double>(y);
    return static_cast<float>(sqrtPositive(dx * dx + dy * dy));
}

inline float length3(const float (&v)[3]) noexcept {
    const double x = static_cast<double>(v[0]), y = static_cast<double>(v[1]),
                 z = static_cast<double>(v[2]);
    return static_cast<float>(sqrtPositive(x * x + y * y + z * z));
}

// ---------------------------------------------------------------------------------------------
// Rounding
// ---------------------------------------------------------------------------------------------

// Round half away from zero, saturating to int32. NaN gives 0.
inline int32_t lroundf(float v) noexcept {
    if (isnan(v)) return 0;
    if (v >= 2147483648.0f) return INT32_MAX;
    if (v <= -2147483648.0f) return INT32_MIN;
    const double d = static_cast<double>(v);
    return static_cast<int32_t>(d < 0.0 ? d - 0.5 : d + 0.5);
}

// ---------------------------------------------------------------------------------------------
// Sine / cosine
// ---------------------------------------------------------------------------------------------

namespace detail {

// Reduces a finite |x| to r in [-pi/4, pi/4] with x = r + quadrant * pi/2 (mod 2 pi).
inline double reduceHalfPi(float x, uint32_t& quadrant) noexcept {
    const uint32_t mag = bitsOf(x) & 0x7FFFFFFFu;
    if (mag < 0x4C000000u) { // |x| < 2^25: n*(pi/2) is accurate to ~4e-9 in double
        const double d = static_cast<double>(x);
        const double k = d * (1.0 / kHalfPiD);
        const int32_t n = static_cast<int32_t>(k < 0.0 ? k - 0.5 : k + 0.5);
        quadrant = static_cast<uint32_t>(n) & 3u;
        return d - static_cast<double>(n) * kHalfPiD;
    }
    // Payne-Hanek: x = m * 2^e with e >= 2. Bits of 2/pi weighing 4 or more against 2^e only add whole
    // turns, so skip the first e-2 of them and multiply m by the next 96. The product is then scaled
    // by 2^-94: two integer bits (the quadrant) on top, fraction below.
    static constexpr uint32_t kTwoOverPi[8] = {0xA2F9836Eu, 0x4E441529u, 0xFC2757D1u, 0xF534DDC0u,
                                               0xDB629599u, 0x3C439041u, 0xFE5163ABu, 0xDEBBC561u};
    const uint32_t e = (mag >> 23) - 150u; // 2..104
    const uint64_t m = (mag & 0x007FFFFFu) | 0x00800000u;
    const uint32_t skip = e - 2u;
    const uint32_t word = skip >> 5, shift = skip & 31u;
    uint32_t w[3];
    for (uint32_t i = 0; i < 3u; ++i) {
        const uint64_t pair =
            (static_cast<uint64_t>(kTwoOverPi[word + i]) << 32) | kTwoOverPi[word + i + 1u];
        w[i] = static_cast<uint32_t>((pair << shift) >> 32);
    }
    // Top 64 bits of m * w (mod 2^96).
    const uint64_t acc = ((m * w[2]) >> 32) + m * w[1] + ((m * w[0]) << 32);
    const uint64_t n = (acc + (uint64_t{1} << 61)) >> 62;
    const int64_t frac = static_cast<int64_t>(acc - (n << 62));
    double r = static_cast<double>(frac) * (kHalfPiD / 4611686018427387904.0);
    uint32_t q = static_cast<uint32_t>(n) & 3u;
    if (signbit(x)) {
        r = -r;
        q = (4u - q) & 3u;
    }
    quadrant = q;
    return r;
}

inline float sinPoly(double r) noexcept {
    const double z = r * r;
    return static_cast<float>(
        r + r * z * (-1.0 / 6.0 + z * (1.0 / 120.0 + z * (-1.0 / 5040.0 + z * (1.0 / 362880.0)))));
}

inline float cosPoly(double r) noexcept {
    const double z = r * r;
    return static_cast<float>(
        1.0 + z * (-0.5 + z * (1.0 / 24.0 + z * (-1.0 / 720.0 + z * (1.0 / 40320.0)))));
}

inline float sinQuadrant(double r, uint32_t q) noexcept {
    const float v = (q & 1u) ? cosPoly(r) : sinPoly(r);
    return (q & 2u) ? -v : v;
}

// ln(x) for finite x > 0 (subnormals included), accurate to ~1e-11 relative.
inline double lnPositive(float x) noexcept {
    int32_t e = 0;
    uint32_t b = bitsOf(x);
    if (b < 0x00800000u) {
        b = bitsOf(x * 8388608.0f);
        e = -23;
    }
    e += static_cast<int32_t>(b >> 23) - 127;
    double m = static_cast<double>(floatOf((b & 0x007FFFFFu) | 0x3F800000u));
    if (m > 1.41421356237309504880) {
        m *= 0.5;
        ++e;
    }
    const double s = (m - 1.0) / (m + 1.0);
    const double z = s * s;
    const double p =
        1.0 + z * (1.0 / 3.0 +
                   z * (1.0 / 5.0 +
                        z * (1.0 / 7.0 + z * (1.0 / 9.0 + z * (1.0 / 11.0 + z * (1.0 / 13.0))))));
    return 2.0 * s * p + static_cast<double>(e) * kLn2D;
}

// e^x for any non-NaN double, rounded once to float (so subnormal results are correct too).
inline float expDouble(double x) noexcept {
    if (x > 89.0) return infinity();
    if (x < -104.0) return 0.0f;
    const double k = x * (1.0 / kLn2D);
    const int32_t n = static_cast<int32_t>(k < 0.0 ? k - 0.5 : k + 0.5);
    const double r = x - static_cast<double>(n) * kLn2D;
    double p = 1.0 / 362880.0;
    p = p * r + 1.0 / 40320.0;
    p = p * r + 1.0 / 5040.0;
    p = p * r + 1.0 / 720.0;
    p = p * r + 1.0 / 120.0;
    p = p * r + 1.0 / 24.0;
    p = p * r + 1.0 / 6.0;
    p = p * r + 0.5;
    p = p * r + 1.0;
    p = p * r + 1.0;
    const double scaled = p * __builtin_bit_cast(double, static_cast<uint64_t>(1023 + n) << 52);
    if (scaled >= 3.4028235677973366e38) return infinity(); // avoids an out-of-range narrowing
    return static_cast<float>(scaled);
}

} // namespace detail

inline float sinf(float x) noexcept {
    if (!isfinite(x)) return quietNan();
    if (x == 0.0f) return x;
    uint32_t q = 0u;
    const double r = detail::reduceHalfPi(x, q);
    return detail::sinQuadrant(r, q);
}

inline float cosf(float x) noexcept {
    if (!isfinite(x)) return quietNan();
    uint32_t q = 0u;
    const double r = detail::reduceHalfPi(x, q);
    return detail::sinQuadrant(r, q + 1u);
}

// ---------------------------------------------------------------------------------------------
// Arc tangent
// ---------------------------------------------------------------------------------------------

inline float atan2f(float y, float x) noexcept {
    if (isnan(x) || isnan(y)) return quietNan();
    const float ax = fabsf(x), ay = fabsf(y);
    double a; // first-quadrant angle
    if (isinf(ax) || isinf(ay)) {
        a = isinf(ax) ? (isinf(ay) ? 0.5 * kHalfPiD : 0.0) : kHalfPiD;
    } else if (ay == 0.0f) {
        a = 0.0;
    } else {
        const bool swap = ay > ax;
        const double hi = static_cast<double>(swap ? ay : ax);
        const double lo = static_cast<double>(swap ? ax : ay);
        // tan(pi/8) split keeps the polynomial argument within +-0.4142.
        const bool upper = lo > 0.41421356237309504880 * hi;
        const double t = upper ? (lo - hi) / (lo + hi) : lo / hi;
        const double z = t * t;
        const double p =
            t + t * z *
                    (-3.33329491539e-1 +
                     z * (1.99777106478e-1 + z * (-1.38776856032e-1 + z * 8.05374449538e-2)));
        a = upper ? p + 0.5 * kHalfPiD : p;
        if (swap) a = kHalfPiD - a;
    }
    if (signbit(x)) a = kPiD - a;
    return copysignf(static_cast<float>(a), y);
}

// ---------------------------------------------------------------------------------------------
// Exponential / power
// ---------------------------------------------------------------------------------------------

inline float expf(float x) noexcept {
    if (isnan(x)) return quietNan();
    return detail::expDouble(static_cast<double>(x));
}

inline float powf(float x, float y) noexcept {
    if (y == 0.0f || x == 1.0f) return 1.0f;
    if (isnan(x) || isnan(y)) return quietNan();
    const float ax = fabsf(x), ay = fabsf(y);
    if (isinf(y)) {
        if (ax == 1.0f) return 1.0f;
        return ((ax > 1.0f) == (y > 0.0f)) ? infinity() : 0.0f;
    }
    // Integer / odd classification of y; every float >= 2^24 is an even integer.
    bool integer = true, odd = false;
    if (ay < 16777216.0f) {
        const int32_t i = static_cast<int32_t>(ay);
        integer = static_cast<float>(i) == ay;
        odd = integer && (i & 1) != 0;
    }
    const float sign = (signbit(x) && odd) ? -1.0f : 1.0f;
    if (ax == 0.0f || isinf(ax)) return ((ax == 0.0f) == (y > 0.0f)) ? sign * 0.0f : sign * infinity();
    if (x < 0.0f && !integer) return quietNan();
    return sign * detail::expDouble(static_cast<double>(y) * detail::lnPositive(ax));
}

} // namespace gamepad::dsp::fm
