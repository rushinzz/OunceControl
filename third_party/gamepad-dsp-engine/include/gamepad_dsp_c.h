/* SPDX-License-Identifier: MIT */
/* C11 API for the gamepad DSP library.
 *
 * Engines are caller-owned plain structs: place them in static storage, on the stack or inside your own
 * types, then call *_init() once. No allocation, no destructor. Units, frames and field semantics are
 * documented in the C++ header named above each section; config structs must be filled by the matching
 * *_config_default() before changing fields.
 *
 * Every function returning gpdsp_status rejects null pointers and engines that were never initialised
 * with GPDSP_INVALID_ARG, leaving outputs untouched. Engines may be copied by assignment.
 */

#ifndef GAMEPAD_DSP_C_H
#define GAMEPAD_DSP_C_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef int32_t gpdsp_status;
enum {
    GPDSP_OK = 0,
    GPDSP_INVALID_ARG = -1,
    GPDSP_INVALID_DATA = -2,
    GPDSP_BAD_CHECKSUM = -3,
    GPDSP_OUT_OF_RANGE = -4
};

/* ---- imu_motion_dsp.hpp ---------------------------------------------------------------------- */

enum { GPDSP_YAW_LOCAL = 0, GPDSP_YAW_WORLD_SPACE = 1, GPDSP_YAW_PLAYER_SPACE = 2 };

typedef struct gpdsp_imu_calibration {
    bool  valid;
    float gyro_bias_raw[3];
    float gyro_scale_rps[3];
    float accel_bias_raw[3];
    float accel_scale_g[3];
} gpdsp_imu_calibration;

typedef struct gpdsp_imu_config {
    bool    auto_bias_calibration;
    float   stationary_gyro_thresh_dps;
    float   stationary_accel_tol_g;
    float   bias_converge_sec;
    float   bias_track_tau_sec;
    bool    enable_one_euro;
    float   min_cutoff_hz;
    float   beta;
    float   d_cutoff_hz;
    float   tightening_thresh_dps;
    float   sensitivity;
    float   accel_curve_gain;
    float   accel_curve_low_dps;
    float   accel_curve_high_dps;
    float   mahony_kp;
    float   mahony_ki;
    uint8_t yaw_space; /* GPDSP_YAW_* */
    float   clutch_ramp_sec;
} gpdsp_imu_config;

typedef struct gpdsp_imu_output {
    float accel_g[3];
    float gyro_raw_rps[3];
    float gyro_filtered_rps[3]; /* pitch, roll, yaw */
    float angle_rev[3];         /* pitch, roll, yaw */
    float quat[4];              /* w, x, y, z */
    float gravity[3];
    float gyro_bias_rps[3];
    bool  is_stationary;
    bool  bias_converged;
    float clutch_gain;
} gpdsp_imu_output;

typedef struct gpdsp_imu { uint64_t opaque[36]; } gpdsp_imu;

/* Uncalibrated defaults (valid == false). */
void gpdsp_imu_calibration_default(gpdsp_imu_calibration* cal);
gpdsp_status gpdsp_parse_dualsense_calibration(const uint8_t* report, size_t len, bool verify_bt_crc32,
                                               gpdsp_imu_calibration* out);
gpdsp_status gpdsp_parse_dualshock4_calibration(const uint8_t* report, size_t len, bool is_bluetooth,
                                                gpdsp_imu_calibration* out);

void gpdsp_imu_config_default(gpdsp_imu_config* cfg);
gpdsp_status gpdsp_imu_init(gpdsp_imu* imu, const gpdsp_imu_config* cfg); /* cfg NULL = defaults */
gpdsp_status gpdsp_imu_reset(gpdsp_imu* imu);
gpdsp_status gpdsp_imu_reset_angles(gpdsp_imu* imu);
gpdsp_status gpdsp_imu_recalibrate_bias(gpdsp_imu* imu);
gpdsp_status gpdsp_imu_update(gpdsp_imu* imu, const float accel_g[3], const float gyro_rps[3], float dt_s,
                              bool clutch_active, gpdsp_imu_output* out);
gpdsp_status gpdsp_imu_update_raw(gpdsp_imu* imu, const gpdsp_imu_calibration* cal,
                                  const int16_t accel_raw[3], const int16_t gyro_raw[3], float dt_s,
                                  bool clutch_active, gpdsp_imu_output* out);

/* ---- stick_dsp.hpp --------------------------------------------------------------------------- */

enum {
    GPDSP_CURVE_LINEAR = 0,
    GPDSP_CURVE_PRECISE = 1,
    GPDSP_CURVE_SNAPPY = 2,
    GPDSP_CURVE_EXPONENTIAL = 3,
    GPDSP_CURVE_SCURVE = 4
};

typedef struct gpdsp_stick_config {
    float   inner_deadzone;
    float   outer_deadzone;
    float   axial_deadzone;
    float   anti_deadzone;
    uint8_t curve; /* GPDSP_CURVE_* */
    float   curve_exponent;
    bool    circular_clamp;
    bool    invert_y;
    bool    auto_center_drift;
} gpdsp_stick_config;

typedef struct gpdsp_stick_output {
    float   x, y;
    int16_t ix, iy;
    float   magnitude;
    float   angle_rad;
} gpdsp_stick_output;

typedef struct gpdsp_stick { uint64_t opaque[8]; } gpdsp_stick;

void gpdsp_stick_config_default(gpdsp_stick_config* cfg);
gpdsp_status gpdsp_stick_init(gpdsp_stick* stick, const gpdsp_stick_config* cfg);
gpdsp_status gpdsp_stick_reset(gpdsp_stick* stick);
gpdsp_status gpdsp_stick_process_norm(gpdsp_stick* stick, float x, float y, float dt_s,
                                      gpdsp_stick_output* out);
gpdsp_status gpdsp_stick_process_u8(gpdsp_stick* stick, uint8_t rx, uint8_t ry, float dt_s,
                                    gpdsp_stick_output* out);
gpdsp_status gpdsp_stick_process_u16(gpdsp_stick* stick, uint16_t rx, uint16_t ry, float dt_s,
                                     gpdsp_stick_output* out);
gpdsp_status gpdsp_stick_process_s16(gpdsp_stick* stick, int16_t rx, int16_t ry, float dt_s,
                                     gpdsp_stick_output* out);

typedef struct gpdsp_trigger_config {
    float deadzone_low;
    float deadzone_high;
    float digital_press_thresh;
    float digital_release_thresh;
    bool  rapid_trigger;
    float rapid_actuate_delta;
    float rapid_release_delta;
    float rapid_min_floor;
} gpdsp_trigger_config;

typedef struct gpdsp_trigger_output {
    float   analog;
    uint8_t analog_u8;
    bool    digital;
} gpdsp_trigger_output;

typedef struct gpdsp_trigger { uint64_t opaque[6]; } gpdsp_trigger;

void gpdsp_trigger_config_default(gpdsp_trigger_config* cfg);
gpdsp_status gpdsp_trigger_init(gpdsp_trigger* trigger, const gpdsp_trigger_config* cfg);
gpdsp_status gpdsp_trigger_reset(gpdsp_trigger* trigger);
gpdsp_status gpdsp_trigger_process_norm(gpdsp_trigger* trigger, float travel, gpdsp_trigger_output* out);
gpdsp_status gpdsp_trigger_process_u8(gpdsp_trigger* trigger, uint8_t raw, gpdsp_trigger_output* out);
gpdsp_status gpdsp_trigger_process_u16(gpdsp_trigger* trigger, uint16_t raw, gpdsp_trigger_output* out);

/* ---- haptics_dsp.hpp ------------------------------------------------------------------------- */

enum {
    GPDSP_ACTUATOR_DUAL_ERM = 0,
    GPDSP_ACTUATOR_XBOX_FOUR_MOTOR = 1,
    GPDSP_ACTUATOR_VOICE_COIL = 2,
    GPDSP_ACTUATOR_LINEAR_RESONANT = 3
};

typedef struct gpdsp_vibration_command {
    float amp_low;
    float freq_low_hz;
    float amp_high;
    float freq_high_hz;
} gpdsp_vibration_command;

typedef struct gpdsp_haptics_config {
    uint8_t actuator; /* GPDSP_ACTUATOR_* */
    float   strength;
    float   perceptual_gamma;
    float   crossover_hz;
    float   erm_min_drive;
    float   erm_kick_boost;
    float   erm_kick_duration_s;
    float   attack_tau_s;
    float   release_tau_s;
    float   trigger_hf_gain;
} gpdsp_haptics_config;

typedef struct gpdsp_dual_motor { uint8_t left_heavy, right_light; } gpdsp_dual_motor;
typedef struct gpdsp_xbox_four_motor {
    uint8_t left_grip, right_grip, left_trigger, right_trigger;
} gpdsp_xbox_four_motor;
typedef struct gpdsp_lra_pulse {
    uint16_t left_period_us, left_duty_us, left_count;
    uint16_t right_period_us, right_duty_us, right_count;
} gpdsp_lra_pulse;

typedef struct gpdsp_haptics_output {
    gpdsp_dual_motor      dual_motor;
    gpdsp_xbox_four_motor xbox_four;
    gpdsp_lra_pulse       lra_pulse;
    float perceived_energy;
    bool  kick_active;
} gpdsp_haptics_output;

typedef struct gpdsp_haptics { uint64_t opaque[14]; } gpdsp_haptics;

void gpdsp_vibration_command_default(gpdsp_vibration_command* cmd);
void gpdsp_haptics_config_default(gpdsp_haptics_config* cfg);
gpdsp_status gpdsp_haptics_init(gpdsp_haptics* haptics, const gpdsp_haptics_config* cfg);
gpdsp_status gpdsp_haptics_reset(gpdsp_haptics* haptics);
gpdsp_status gpdsp_haptics_update(gpdsp_haptics* haptics, const gpdsp_vibration_command* cmd, float dt_s,
                                  gpdsp_haptics_output* out);

enum { GPDSP_ADAPTIVE_TRIGGER_BLOCK_SIZE = 11 };
enum {
    GPDSP_TRIGGER_OFF = 0,
    GPDSP_TRIGGER_CONTINUOUS_RESISTANCE = 1,
    GPDSP_TRIGGER_SECTION_CLICK = 2,
    GPDSP_TRIGGER_WEAPON_TWO_STAGE = 3,
    GPDSP_TRIGGER_BOW_TENSION = 4,
    GPDSP_TRIGGER_MACHINE_VIBRATION = 5,
    GPDSP_TRIGGER_HAPTIC_SYNCED_RECOIL = 6
};

typedef struct gpdsp_adaptive_trigger_params {
    uint8_t mode; /* GPDSP_TRIGGER_* */
    float   start;
    float   end;
    float   strength;
    float   snap;
    float   frequency_hz;
} gpdsp_adaptive_trigger_params;

/* One per physical trigger; zero-initialise. */
typedef struct gpdsp_adaptive_trigger_state {
    float   quiet_s;
    uint8_t frequency;
    uint8_t amplitude;
    bool    vibrating;
} gpdsp_adaptive_trigger_state;

void gpdsp_adaptive_trigger_params_default(gpdsp_adaptive_trigger_params* params);
/* live and state may both be NULL for the static modes. */
gpdsp_status gpdsp_encode_adaptive_trigger(const gpdsp_adaptive_trigger_params* params,
                                           const gpdsp_vibration_command* live, float dt_s,
                                           gpdsp_adaptive_trigger_state* state,
                                           uint8_t out[GPDSP_ADAPTIVE_TRIGGER_BLOCK_SIZE]);

/* ---- trackpad_dsp.hpp ------------------------------------------------------------------------ */

typedef struct gpdsp_trackpad_config {
    float   pad_width;
    float   pad_height;
    bool    centered_origin;
    bool    invert_y;
    float   edge_reject_margin;
    float   sensitivity;
    float   full_scale_speed;
    bool    enable_one_euro;
    float   min_cutoff_hz;
    float   beta;
    bool    enable_trackball;
    float   trackball_friction;
    float   trackball_min_speed;
    float   haptic_tick_step;
    uint8_t radial_zones;
} gpdsp_trackpad_config;

typedef struct gpdsp_touch_point {
    bool    active;
    uint8_t id;
    float   x;
    float   y;
} gpdsp_touch_point;

typedef struct gpdsp_trackpad_output {
    float  vel_x, vel_y;
    float  scroll_x, scroll_y;
    float  pinch_delta;
    int8_t radial_zone;
    bool   haptic_tick;
    bool   coasting;
    bool   edge_rejected;
} gpdsp_trackpad_output;

typedef struct gpdsp_trackpad { uint64_t opaque[20]; } gpdsp_trackpad;

void gpdsp_trackpad_config_default(gpdsp_trackpad_config* cfg);
gpdsp_status gpdsp_trackpad_init(gpdsp_trackpad* pad, const gpdsp_trackpad_config* cfg);
gpdsp_status gpdsp_trackpad_reset(gpdsp_trackpad* pad);
/* touches may be NULL when count is 0. */
gpdsp_status gpdsp_trackpad_update(gpdsp_trackpad* pad, const gpdsp_touch_point* touches, size_t count,
                                   float dt_s, gpdsp_trackpad_output* out);

#ifdef __cplusplus
}
#endif

#endif /* GAMEPAD_DSP_C_H */
