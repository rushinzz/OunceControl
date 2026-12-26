// SPDX-License-Identifier: MIT
// Embedded-Safe Zero-Heap Freestanding Gamepad Signal Processing & Haptics Engine Spec.
//
// Zero-dependency freestanding C++20 contract header (<cstddef>, <cstdint> only).
// Designed for real-time 60-1000 Hz bare-metal AArch64 controller pipelines
// (-mcpu=cortex-a78c+crypto -mtp=soft -fPIE -fno-exceptions -fno-rtti, zero heap/stdio/libm).

#pragma once

#include <cstddef>
#include <cstdint>

namespace gamepad::dsp {

constexpr float kPiF    = 3.14159265358979323846f;
constexpr float kTwoPiF = 6.28318530717958647692f;
constexpr float kDegToRadF = kPiF / 180.0f;
constexpr float kRadToDegF = 180.0f / kPiF;
constexpr float kRadToRevF = 1.0f / kTwoPiF;
constexpr float kRevToRadF = kTwoPiF;

// Default DualSense / DS4 uncalibrated scales (fallback when factory report is unavailable)
constexpr float kDefaultAccelLsbPerG       = 8192.0f;
constexpr float kDefaultGyroLsbPerDegSec   = 16.0f;   // 2000 dps / 32768 ~= 16.384; Sony spec ~16
constexpr float kDefaultGyroScaleRevPerSec = 1.0f / (16.0f * 360.0f);

constexpr size_t kDualSenseCalReportBytes  = 41u; // Feature 0x05 (1B ID + 36B data + 4B CRC on BT)
constexpr size_t kDualShock4UsbCalBytes    = 37u; // Feature 0x02 (1B ID + 36B data)
constexpr size_t kDualShock4BtCalBytes     = 41u; // Feature 0x05 (1B ID + 36B data + 4B CRC)
constexpr size_t kAdaptiveTriggerBlockSize = 11u; // 1B mode + 10B effect parameters

enum class Status : int32_t {
    Ok             = 0,
    InvalidArg     = -1,
    InvalidData    = -2,
    BadChecksum    = -3,
    OutOfRange     = -4,
};

enum class StickCurveKind : uint8_t {
    Linear      = 0u,
    Precise     = 1u, // Cubic center precision
    Snappy      = 2u, // Faster initial ramp
    Exponential = 3u, // Configurable gamma power curve
    SCurve      = 4u, // Smoothstep S-curve
};

enum class ActuatorKind : uint8_t {
    DualErm         = 0u, // Heavy + light eccentric rotating mass motors (stiction kick-start)
    XboxFourMotor   = 1u, // Main grips + LT/RT impulse triggers
    VoiceCoilHaptic = 2u, // Wideband voice-coil actuator pair
    LinearResonant  = 3u, // Narrowband LRA pulse actuators (period/duty/count)
};

enum class AdaptiveTriggerMode : uint8_t {
    Off                  = 0u,
    ContinuousResistance = 1u,
    SectionClick         = 2u,
    WeaponTwoStage       = 3u,
    BowTension           = 4u,
    MachineVibration     = 5u,
    HapticSyncedRecoil   = 6u,
};

enum class YawSpace : uint8_t {
    Local      = 0u, // Raw controller-frame pitch/roll/yaw
    WorldSpace = 1u, // Gravity-aligned yaw projected onto horizontal plane
    PlayerSpace = 2u, // Combined yaw+roll projected onto horizontal turning axis
};

struct ImuCalibration {
    bool  valid = false;
    float gyro_bias_raw[3]   = {0.0f, 0.0f, 0.0f}; // Raw LSB zero-rate offsets
    float gyro_scale_rps[3]  = {kDefaultGyroScaleRevPerSec,
                                kDefaultGyroScaleRevPerSec,
                                kDefaultGyroScaleRevPerSec}; // LSB -> rev/s
    float accel_bias_raw[3]  = {0.0f, 0.0f, 0.0f}; // Raw LSB zero-g midpoint offsets
    float accel_scale_g[3]   = {1.0f / kDefaultAccelLsbPerG,
                                1.0f / kDefaultAccelLsbPerG,
                                1.0f / kDefaultAccelLsbPerG}; // LSB -> g
};

struct VibrationCommand {
    float amp_low     = 0.0f;   // [0.0, 1.0]
    float freq_low_hz = 160.0f; // Typical 40..600 Hz
    float amp_high    = 0.0f;   // [0.0, 1.0]
    float freq_high_hz = 320.0f; // Typical 80..1280 Hz
};

struct DualMotorOut {
    uint8_t left_heavy  = 0u; // 0..255
    uint8_t right_light = 0u; // 0..255
};

struct XboxFourMotorOut {
    uint8_t left_grip     = 0u; // 0..100
    uint8_t right_grip    = 0u; // 0..100
    uint8_t left_trigger  = 0u; // 0..100
    uint8_t right_trigger = 0u; // 0..100
};

struct LraPulseOut {
    uint16_t left_period_us  = 0u;
    uint16_t left_duty_us    = 0u;
    uint16_t left_count      = 0u;
    uint16_t right_period_us = 0u;
    uint16_t right_duty_us   = 0u;
    uint16_t right_count     = 0u;
};

} // namespace gamepad::dsp
