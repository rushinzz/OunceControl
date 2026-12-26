// SPDX-License-Identifier: MIT
// 6-axis IMU: Sony factory calibration parsers and a gyro-aiming / orientation engine.
//
// Frames
//   Controller frame (update(), all ImuOutput vectors): right-handed, controller flat on a table,
//     x = right, y = forward (away from the player), z = up.
//     Rotation index 0 = pitch (+ nose up), 1 = roll (+ right side down), 2 = yaw (+ turn left).
//     A resting accelerometer therefore reads {0, 0, +1} g.
//   Sony HID frame (updateRaw(), ImuCalibration): sensor report order, x = right, y = up,
//     z = towards the player; gyro order pitch, yaw, roll. updateRaw() converts to the frame above.

#pragma once

#include "gamepad_dsp_spec.hpp"

namespace gamepad::dsp {

// DualSense feature report 0x05. Needs 37 bytes, or 41 when verify_bt_crc32 is set.
// On any failure `out` holds the uncalibrated defaults with valid == false.
//   InvalidArg   null report or too short
//   InvalidData  wrong report ID, or implausible calibration (clones: all 0x00 / 0xFF, inverted...)
//   BadChecksum  CRC-32 mismatch
Status parseDualSenseImuCalibration(const uint8_t* report, size_t len, bool verify_bt_crc32,
                                    ImuCalibration& out) noexcept;

// DualShock 4: USB feature report 0x02 (37 bytes) or Bluetooth feature report 0x05 (41 bytes, CRC-32
// always verified). As in Linux hid-playstation.c and SDL3, the USB report stores the gyro references
// in pairs (pitch+, pitch-, yaw+, ...) and the Bluetooth one interleaves them (pitch+, yaw+, roll+,
// pitch-, ...).
Status parseDualShock4ImuCalibration(const uint8_t* report, size_t len, bool is_bluetooth,
                                     ImuCalibration& out) noexcept;

struct ImuConfig {
    // Automatic zero-rate bias tracking while the controller is at rest.
    bool  auto_bias_calibration      = true;
    float stationary_gyro_thresh_dps = 1.8f;  // Max rate (fluctuation, or bias-removed) to count as still
    float stationary_accel_tol_g     = 0.08f; // Max | |accel| - 1 g | to count as still
    float bias_converge_sec          = 0.6f;  // Stillness needed for the first bias estimate
    float bias_track_tau_sec         = 8.0f;  // Thermal drift tracking once converged

    // One-Euro filter on the angular rate, in deg/s.
    bool  enable_one_euro = true;
    float min_cutoff_hz   = 1.5f;
    float beta            = 0.03f; // Hz of extra cutoff per deg/s^2
    float d_cutoff_hz     = 1.0f;

    float tightening_thresh_dps = 0.5f; // Cubic ramp to zero below this rate (0 = off)
    float sensitivity           = 1.0f; // 0.1 .. 5
    float accel_curve_gain      = 0.0f; // Extra gain at accel_curve_high_dps (0 = linear)
    float accel_curve_low_dps   = 15.0f;
    float accel_curve_high_dps  = 120.0f;

    float mahony_kp = 1.5f;
    float mahony_ki = 0.02f;

    YawSpace yaw_space  = YawSpace::Local;
    float clutch_ramp_sec = 0.025f; // Gain ramp when clutch_active toggles
};

struct ImuOutput {
    float accel_g[3]           = {0.0f, 0.0f, 0.0f};
    float gyro_raw_rps[3]      = {0.0f, 0.0f, 0.0f}; // Input rate, bias included
    float gyro_filtered_rps[3] = {0.0f, 0.0f, 0.0f}; // [pitch, roll, yaw] rev/s, ready for aiming
    float angle_rev[3]         = {0.0f, 0.0f, 0.0f}; // Integral of gyro_filtered_rps, revolutions
    float quat[4]              = {1.0f, 0.0f, 0.0f, 0.0f}; // Controller -> world (z up), [w, x, y, z]
    float gravity[3]           = {0.0f, 0.0f, -1.0f}; // Unit "down" direction in the controller frame
    float gyro_bias_rps[3]     = {0.0f, 0.0f, 0.0f};
    bool  is_stationary  = false;
    bool  bias_converged = false;
    float clutch_gain    = 0.0f; // 0 .. 1
};

// One instance per controller. Trivially destructible; constant-initialised when static.
class ImuMotionEngine {
public:
    void init(const ImuConfig& cfg) noexcept; // Sanitises cfg, then reset()
    void reset() noexcept;                    // Clears all state, learned bias included
    void resetAngles() noexcept;              // Zeroes angle_rev only
    // Relearns the bias at the next stillness. Works with auto_bias_calibration off (one-shot). The old
    // estimate stays in use until the new one is available.
    void recalibrateBias() noexcept;

    // Rates in rev/s, acceleration in g, controller frame. clutch_active == true engages the output
    // (e.g. "stick touched"); false fades it to zero. Bias and orientation tracking always run.
    // Non-finite samples count as "no rotation" / "no accelerometer". dt_s is clamped to
    // [0.00025, 0.05].
    void update(const float accel_g[3], const float gyro_rps[3], float dt_s, bool clutch_active,
                ImuOutput& out) noexcept;

    // Same, from raw HID samples: accel_raw {x, y, z}, gyro_raw {pitch, yaw, roll}.
    void updateRaw(const ImuCalibration& cal, const int16_t accel_raw[3], const int16_t gyro_raw[3],
                   float dt_s, bool clutch_active, ImuOutput& out) noexcept;

    const ImuConfig& config() const noexcept { return cfg_; }

private:
    void trackBias(const float (&accel)[3], bool accel_ok, const float (&gyro)[3], bool gyro_ok,
                   float dt) noexcept;
    void updateOrientation(const float (&accel)[3], bool accel_ok, const float (&rate)[3],
                           float dt) noexcept;

    ImuConfig cfg_{};
    double angle_[3]     = {0.0, 0.0, 0.0};
    float  quat_[4]      = {1.0f, 0.0f, 0.0f, 0.0f};
    float  integral_[3]  = {0.0f, 0.0f, 0.0f}; // Mahony integral term, rad/s
    float  bias_[3]      = {0.0f, 0.0f, 0.0f}; // rev/s
    float  accel_[3]     = {0.0f, 0.0f, 0.0f}; // Last good sample
    float  still_gyro_[3]  = {0.0f, 0.0f, 0.0f}; // Means over the current quiet window
    float  still_accel_[3] = {0.0f, 0.0f, 0.0f};
    float  still_var_    = 0.0f; // deg^2/s^2
    float  still_age_    = 0.0f; // Length of the quiet window, s
    float  rate_f_[3]    = {0.0f, 0.0f, 0.0f}; // One-Euro state, deg/s
    float  rate_d_[3]    = {0.0f, 0.0f, 0.0f};
    float  clutch_pos_   = 0.0f;
    bool   rate_primed_   = false;
    bool   clutch_primed_ = false;
    bool   oriented_      = false;
    bool   converged_     = false;
    bool   recal_request_ = false;
    bool   stationary_    = false;
    bool   reacquiring_   = false;
};

} // namespace gamepad::dsp
