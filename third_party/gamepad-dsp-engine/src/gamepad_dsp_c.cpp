// SPDX-License-Identifier: MIT
#include "gamepad_dsp_c.h"

#include <new> // placement new only

#include "gamepad_dsp.hpp"

namespace dsp = gamepad::dsp;

namespace {

// ---- C structs mirror the C++ ones; prove it, then convert by value. -----------------------------

#define SAME_FIELD(CType, CppType, field) \
    static_assert(offsetof(CType, field) == offsetof(CppType, field) && \
                  sizeof(CType::field) == sizeof(CppType::field), #CType "." #field)

SAME_FIELD(gpdsp_imu_calibration, dsp::ImuCalibration, valid);
SAME_FIELD(gpdsp_imu_calibration, dsp::ImuCalibration, gyro_bias_raw);
SAME_FIELD(gpdsp_imu_calibration, dsp::ImuCalibration, gyro_scale_rps);
SAME_FIELD(gpdsp_imu_calibration, dsp::ImuCalibration, accel_bias_raw);
SAME_FIELD(gpdsp_imu_calibration, dsp::ImuCalibration, accel_scale_g);

SAME_FIELD(gpdsp_imu_config, dsp::ImuConfig, auto_bias_calibration);
SAME_FIELD(gpdsp_imu_config, dsp::ImuConfig, stationary_gyro_thresh_dps);
SAME_FIELD(gpdsp_imu_config, dsp::ImuConfig, stationary_accel_tol_g);
SAME_FIELD(gpdsp_imu_config, dsp::ImuConfig, bias_converge_sec);
SAME_FIELD(gpdsp_imu_config, dsp::ImuConfig, bias_track_tau_sec);
SAME_FIELD(gpdsp_imu_config, dsp::ImuConfig, enable_one_euro);
SAME_FIELD(gpdsp_imu_config, dsp::ImuConfig, min_cutoff_hz);
SAME_FIELD(gpdsp_imu_config, dsp::ImuConfig, beta);
SAME_FIELD(gpdsp_imu_config, dsp::ImuConfig, d_cutoff_hz);
SAME_FIELD(gpdsp_imu_config, dsp::ImuConfig, tightening_thresh_dps);
SAME_FIELD(gpdsp_imu_config, dsp::ImuConfig, sensitivity);
SAME_FIELD(gpdsp_imu_config, dsp::ImuConfig, accel_curve_gain);
SAME_FIELD(gpdsp_imu_config, dsp::ImuConfig, accel_curve_low_dps);
SAME_FIELD(gpdsp_imu_config, dsp::ImuConfig, accel_curve_high_dps);
SAME_FIELD(gpdsp_imu_config, dsp::ImuConfig, mahony_kp);
SAME_FIELD(gpdsp_imu_config, dsp::ImuConfig, mahony_ki);
SAME_FIELD(gpdsp_imu_config, dsp::ImuConfig, yaw_space);
SAME_FIELD(gpdsp_imu_config, dsp::ImuConfig, clutch_ramp_sec);

SAME_FIELD(gpdsp_imu_output, dsp::ImuOutput, accel_g);
SAME_FIELD(gpdsp_imu_output, dsp::ImuOutput, gyro_raw_rps);
SAME_FIELD(gpdsp_imu_output, dsp::ImuOutput, gyro_filtered_rps);
SAME_FIELD(gpdsp_imu_output, dsp::ImuOutput, angle_rev);
SAME_FIELD(gpdsp_imu_output, dsp::ImuOutput, quat);
SAME_FIELD(gpdsp_imu_output, dsp::ImuOutput, gravity);
SAME_FIELD(gpdsp_imu_output, dsp::ImuOutput, gyro_bias_rps);
SAME_FIELD(gpdsp_imu_output, dsp::ImuOutput, is_stationary);
SAME_FIELD(gpdsp_imu_output, dsp::ImuOutput, bias_converged);
SAME_FIELD(gpdsp_imu_output, dsp::ImuOutput, clutch_gain);

SAME_FIELD(gpdsp_stick_config, dsp::StickConfig, inner_deadzone);
SAME_FIELD(gpdsp_stick_config, dsp::StickConfig, outer_deadzone);
SAME_FIELD(gpdsp_stick_config, dsp::StickConfig, axial_deadzone);
SAME_FIELD(gpdsp_stick_config, dsp::StickConfig, anti_deadzone);
SAME_FIELD(gpdsp_stick_config, dsp::StickConfig, curve);
SAME_FIELD(gpdsp_stick_config, dsp::StickConfig, curve_exponent);
SAME_FIELD(gpdsp_stick_config, dsp::StickConfig, circular_clamp);
SAME_FIELD(gpdsp_stick_config, dsp::StickConfig, invert_y);
SAME_FIELD(gpdsp_stick_config, dsp::StickConfig, auto_center_drift);

SAME_FIELD(gpdsp_stick_output, dsp::StickOutput, x);
SAME_FIELD(gpdsp_stick_output, dsp::StickOutput, y);
SAME_FIELD(gpdsp_stick_output, dsp::StickOutput, ix);
SAME_FIELD(gpdsp_stick_output, dsp::StickOutput, iy);
SAME_FIELD(gpdsp_stick_output, dsp::StickOutput, magnitude);
SAME_FIELD(gpdsp_stick_output, dsp::StickOutput, angle_rad);

SAME_FIELD(gpdsp_trigger_config, dsp::TriggerConfig, deadzone_low);
SAME_FIELD(gpdsp_trigger_config, dsp::TriggerConfig, deadzone_high);
SAME_FIELD(gpdsp_trigger_config, dsp::TriggerConfig, digital_press_thresh);
SAME_FIELD(gpdsp_trigger_config, dsp::TriggerConfig, digital_release_thresh);
SAME_FIELD(gpdsp_trigger_config, dsp::TriggerConfig, rapid_trigger);
SAME_FIELD(gpdsp_trigger_config, dsp::TriggerConfig, rapid_actuate_delta);
SAME_FIELD(gpdsp_trigger_config, dsp::TriggerConfig, rapid_release_delta);
SAME_FIELD(gpdsp_trigger_config, dsp::TriggerConfig, rapid_min_floor);

SAME_FIELD(gpdsp_trigger_output, dsp::TriggerOutput, analog);
SAME_FIELD(gpdsp_trigger_output, dsp::TriggerOutput, analog_u8);
SAME_FIELD(gpdsp_trigger_output, dsp::TriggerOutput, digital);

SAME_FIELD(gpdsp_vibration_command, dsp::VibrationCommand, amp_low);
SAME_FIELD(gpdsp_vibration_command, dsp::VibrationCommand, freq_low_hz);
SAME_FIELD(gpdsp_vibration_command, dsp::VibrationCommand, amp_high);
SAME_FIELD(gpdsp_vibration_command, dsp::VibrationCommand, freq_high_hz);

SAME_FIELD(gpdsp_haptics_config, dsp::HapticsConfig, actuator);
SAME_FIELD(gpdsp_haptics_config, dsp::HapticsConfig, strength);
SAME_FIELD(gpdsp_haptics_config, dsp::HapticsConfig, perceptual_gamma);
SAME_FIELD(gpdsp_haptics_config, dsp::HapticsConfig, crossover_hz);
SAME_FIELD(gpdsp_haptics_config, dsp::HapticsConfig, erm_min_drive);
SAME_FIELD(gpdsp_haptics_config, dsp::HapticsConfig, erm_kick_boost);
SAME_FIELD(gpdsp_haptics_config, dsp::HapticsConfig, erm_kick_duration_s);
SAME_FIELD(gpdsp_haptics_config, dsp::HapticsConfig, attack_tau_s);
SAME_FIELD(gpdsp_haptics_config, dsp::HapticsConfig, release_tau_s);
SAME_FIELD(gpdsp_haptics_config, dsp::HapticsConfig, trigger_hf_gain);

SAME_FIELD(gpdsp_dual_motor, dsp::DualMotorOut, left_heavy);
SAME_FIELD(gpdsp_dual_motor, dsp::DualMotorOut, right_light);
SAME_FIELD(gpdsp_xbox_four_motor, dsp::XboxFourMotorOut, left_grip);
SAME_FIELD(gpdsp_xbox_four_motor, dsp::XboxFourMotorOut, right_grip);
SAME_FIELD(gpdsp_xbox_four_motor, dsp::XboxFourMotorOut, left_trigger);
SAME_FIELD(gpdsp_xbox_four_motor, dsp::XboxFourMotorOut, right_trigger);
SAME_FIELD(gpdsp_lra_pulse, dsp::LraPulseOut, left_period_us);
SAME_FIELD(gpdsp_lra_pulse, dsp::LraPulseOut, left_duty_us);
SAME_FIELD(gpdsp_lra_pulse, dsp::LraPulseOut, left_count);
SAME_FIELD(gpdsp_lra_pulse, dsp::LraPulseOut, right_period_us);
SAME_FIELD(gpdsp_lra_pulse, dsp::LraPulseOut, right_duty_us);
SAME_FIELD(gpdsp_lra_pulse, dsp::LraPulseOut, right_count);
SAME_FIELD(gpdsp_haptics_output, dsp::HapticsOutput, dual_motor);
SAME_FIELD(gpdsp_haptics_output, dsp::HapticsOutput, xbox_four);
SAME_FIELD(gpdsp_haptics_output, dsp::HapticsOutput, lra_pulse);
SAME_FIELD(gpdsp_haptics_output, dsp::HapticsOutput, perceived_energy);
SAME_FIELD(gpdsp_haptics_output, dsp::HapticsOutput, kick_active);

SAME_FIELD(gpdsp_adaptive_trigger_params, dsp::AdaptiveTriggerParams, mode);
SAME_FIELD(gpdsp_adaptive_trigger_params, dsp::AdaptiveTriggerParams, start);
SAME_FIELD(gpdsp_adaptive_trigger_params, dsp::AdaptiveTriggerParams, end);
SAME_FIELD(gpdsp_adaptive_trigger_params, dsp::AdaptiveTriggerParams, strength);
SAME_FIELD(gpdsp_adaptive_trigger_params, dsp::AdaptiveTriggerParams, snap);
SAME_FIELD(gpdsp_adaptive_trigger_params, dsp::AdaptiveTriggerParams, frequency_hz);
SAME_FIELD(gpdsp_adaptive_trigger_state, dsp::AdaptiveTriggerState, quiet_s);
SAME_FIELD(gpdsp_adaptive_trigger_state, dsp::AdaptiveTriggerState, frequency);
SAME_FIELD(gpdsp_adaptive_trigger_state, dsp::AdaptiveTriggerState, amplitude);
SAME_FIELD(gpdsp_adaptive_trigger_state, dsp::AdaptiveTriggerState, vibrating);

SAME_FIELD(gpdsp_trackpad_config, dsp::TrackpadConfig, pad_width);
SAME_FIELD(gpdsp_trackpad_config, dsp::TrackpadConfig, pad_height);
SAME_FIELD(gpdsp_trackpad_config, dsp::TrackpadConfig, centered_origin);
SAME_FIELD(gpdsp_trackpad_config, dsp::TrackpadConfig, invert_y);
SAME_FIELD(gpdsp_trackpad_config, dsp::TrackpadConfig, edge_reject_margin);
SAME_FIELD(gpdsp_trackpad_config, dsp::TrackpadConfig, sensitivity);
SAME_FIELD(gpdsp_trackpad_config, dsp::TrackpadConfig, full_scale_speed);
SAME_FIELD(gpdsp_trackpad_config, dsp::TrackpadConfig, enable_one_euro);
SAME_FIELD(gpdsp_trackpad_config, dsp::TrackpadConfig, min_cutoff_hz);
SAME_FIELD(gpdsp_trackpad_config, dsp::TrackpadConfig, beta);
SAME_FIELD(gpdsp_trackpad_config, dsp::TrackpadConfig, enable_trackball);
SAME_FIELD(gpdsp_trackpad_config, dsp::TrackpadConfig, trackball_friction);
SAME_FIELD(gpdsp_trackpad_config, dsp::TrackpadConfig, trackball_min_speed);
SAME_FIELD(gpdsp_trackpad_config, dsp::TrackpadConfig, haptic_tick_step);
SAME_FIELD(gpdsp_trackpad_config, dsp::TrackpadConfig, radial_zones);

SAME_FIELD(gpdsp_touch_point, dsp::TouchPoint, active);
SAME_FIELD(gpdsp_touch_point, dsp::TouchPoint, id);
SAME_FIELD(gpdsp_touch_point, dsp::TouchPoint, x);
SAME_FIELD(gpdsp_touch_point, dsp::TouchPoint, y);

SAME_FIELD(gpdsp_trackpad_output, dsp::TrackpadOutput, vel_x);
SAME_FIELD(gpdsp_trackpad_output, dsp::TrackpadOutput, vel_y);
SAME_FIELD(gpdsp_trackpad_output, dsp::TrackpadOutput, scroll_x);
SAME_FIELD(gpdsp_trackpad_output, dsp::TrackpadOutput, scroll_y);
SAME_FIELD(gpdsp_trackpad_output, dsp::TrackpadOutput, pinch_delta);
SAME_FIELD(gpdsp_trackpad_output, dsp::TrackpadOutput, radial_zone);
SAME_FIELD(gpdsp_trackpad_output, dsp::TrackpadOutput, haptic_tick);
SAME_FIELD(gpdsp_trackpad_output, dsp::TrackpadOutput, coasting);
SAME_FIELD(gpdsp_trackpad_output, dsp::TrackpadOutput, edge_rejected);

#undef SAME_FIELD

template <class To, class From>
void convert(To& to, const From& from) noexcept {
    static_assert(sizeof(To) == sizeof(From) && alignof(To) == alignof(From));
    static_assert(__is_trivially_copyable(To) && __is_trivially_copyable(From));
    __builtin_memcpy(static_cast<void*>(&to), &from, sizeof(To));
}

template <class To, class From>
To converted(const From& from) noexcept {
    To to{};
    convert(to, from);
    return to;
}

// ---- Engine handles ------------------------------------------------------------------------------

constexpr uint64_t kMagic = 0x47504453'50763031ull; // "GPDSPv01"

template <class Engine>
struct Box {
    uint64_t magic;
    Engine engine;
};

template <class Engine, class Handle>
constexpr void checkHandle() noexcept {
    static_assert(sizeof(Box<Engine>) <= sizeof(Handle), "grow the opaque array");
    static_assert(alignof(Box<Engine>) <= alignof(Handle));
    static_assert(__is_trivially_copyable(Engine)); // Implies a trivial destructor
}

template <class Engine, class Config, class Handle, class CConfig>
gpdsp_status create(Handle* h, const CConfig* cfg) noexcept {
    checkHandle<Engine, Handle>();
    if (h == nullptr) return GPDSP_INVALID_ARG;
    auto* box = ::new (static_cast<void*>(h->opaque)) Box<Engine>{kMagic, Engine{}};
    box->engine.init(cfg != nullptr ? converted<Config>(*cfg) : Config{});
    return GPDSP_OK;
}

// Null when the handle is null or was never initialised.
template <class Engine, class Handle>
Engine* open(Handle* h) noexcept {
    checkHandle<Engine, Handle>();
    if (h == nullptr || h->opaque[0] != kMagic) return nullptr;
    return &__builtin_launder(reinterpret_cast<Box<Engine>*>(h->opaque))->engine;
}

template <class CType, class CppType>
void writeDefault(CType* out) noexcept {
    if (out != nullptr) convert(*out, CppType{});
}

constexpr gpdsp_status toC(dsp::Status s) noexcept { return static_cast<gpdsp_status>(s); }

static_assert(toC(dsp::Status::Ok) == GPDSP_OK && toC(dsp::Status::InvalidArg) == GPDSP_INVALID_ARG &&
              toC(dsp::Status::InvalidData) == GPDSP_INVALID_DATA &&
              toC(dsp::Status::BadChecksum) == GPDSP_BAD_CHECKSUM &&
              toC(dsp::Status::OutOfRange) == GPDSP_OUT_OF_RANGE);
static_assert(static_cast<int>(dsp::YawSpace::PlayerSpace) == GPDSP_YAW_PLAYER_SPACE &&
              static_cast<int>(dsp::StickCurveKind::SCurve) == GPDSP_CURVE_SCURVE &&
              static_cast<int>(dsp::ActuatorKind::LinearResonant) == GPDSP_ACTUATOR_LINEAR_RESONANT &&
              static_cast<int>(dsp::AdaptiveTriggerMode::HapticSyncedRecoil) ==
                  GPDSP_TRIGGER_HAPTIC_SYNCED_RECOIL &&
              static_cast<size_t>(GPDSP_ADAPTIVE_TRIGGER_BLOCK_SIZE) == dsp::kAdaptiveTriggerBlockSize);

} // namespace

extern "C" {

// ---- IMU -------------------------------------------------------------------------------------------

void gpdsp_imu_calibration_default(gpdsp_imu_calibration* cal) {
    writeDefault<gpdsp_imu_calibration, dsp::ImuCalibration>(cal);
}

gpdsp_status gpdsp_parse_dualsense_calibration(const uint8_t* report, size_t len, bool verify_bt_crc32,
                                               gpdsp_imu_calibration* out) {
    if (out == nullptr) return GPDSP_INVALID_ARG;
    dsp::ImuCalibration cal{};
    const dsp::Status s = dsp::parseDualSenseImuCalibration(report, len, verify_bt_crc32, cal);
    convert(*out, cal);
    return toC(s);
}

gpdsp_status gpdsp_parse_dualshock4_calibration(const uint8_t* report, size_t len, bool is_bluetooth,
                                                gpdsp_imu_calibration* out) {
    if (out == nullptr) return GPDSP_INVALID_ARG;
    dsp::ImuCalibration cal{};
    const dsp::Status s = dsp::parseDualShock4ImuCalibration(report, len, is_bluetooth, cal);
    convert(*out, cal);
    return toC(s);
}

void gpdsp_imu_config_default(gpdsp_imu_config* cfg) { writeDefault<gpdsp_imu_config, dsp::ImuConfig>(cfg); }

gpdsp_status gpdsp_imu_init(gpdsp_imu* imu, const gpdsp_imu_config* cfg) {
    return create<dsp::ImuMotionEngine, dsp::ImuConfig>(imu, cfg);
}

gpdsp_status gpdsp_imu_reset(gpdsp_imu* imu) {
    auto* e = open<dsp::ImuMotionEngine>(imu);
    if (e == nullptr) return GPDSP_INVALID_ARG;
    e->reset();
    return GPDSP_OK;
}

gpdsp_status gpdsp_imu_reset_angles(gpdsp_imu* imu) {
    auto* e = open<dsp::ImuMotionEngine>(imu);
    if (e == nullptr) return GPDSP_INVALID_ARG;
    e->resetAngles();
    return GPDSP_OK;
}

gpdsp_status gpdsp_imu_recalibrate_bias(gpdsp_imu* imu) {
    auto* e = open<dsp::ImuMotionEngine>(imu);
    if (e == nullptr) return GPDSP_INVALID_ARG;
    e->recalibrateBias();
    return GPDSP_OK;
}

gpdsp_status gpdsp_imu_update(gpdsp_imu* imu, const float accel_g[3], const float gyro_rps[3], float dt_s,
                              bool clutch_active, gpdsp_imu_output* out) {
    auto* e = open<dsp::ImuMotionEngine>(imu);
    if (e == nullptr || accel_g == nullptr || gyro_rps == nullptr || out == nullptr) return GPDSP_INVALID_ARG;
    dsp::ImuOutput o{};
    e->update(accel_g, gyro_rps, dt_s, clutch_active, o);
    convert(*out, o);
    return GPDSP_OK;
}

gpdsp_status gpdsp_imu_update_raw(gpdsp_imu* imu, const gpdsp_imu_calibration* cal, const int16_t accel_raw[3],
                                  const int16_t gyro_raw[3], float dt_s, bool clutch_active,
                                  gpdsp_imu_output* out) {
    auto* e = open<dsp::ImuMotionEngine>(imu);
    if (e == nullptr || cal == nullptr || accel_raw == nullptr || gyro_raw == nullptr || out == nullptr)
        return GPDSP_INVALID_ARG;
    dsp::ImuOutput o{};
    e->updateRaw(converted<dsp::ImuCalibration>(*cal), accel_raw, gyro_raw, dt_s, clutch_active, o);
    convert(*out, o);
    return GPDSP_OK;
}

// ---- Stick / trigger -------------------------------------------------------------------------------

void gpdsp_stick_config_default(gpdsp_stick_config* cfg) {
    writeDefault<gpdsp_stick_config, dsp::StickConfig>(cfg);
}

gpdsp_status gpdsp_stick_init(gpdsp_stick* stick, const gpdsp_stick_config* cfg) {
    return create<dsp::StickProcessor, dsp::StickConfig>(stick, cfg);
}

gpdsp_status gpdsp_stick_reset(gpdsp_stick* stick) {
    auto* e = open<dsp::StickProcessor>(stick);
    if (e == nullptr) return GPDSP_INVALID_ARG;
    e->reset();
    return GPDSP_OK;
}

gpdsp_status gpdsp_stick_process_norm(gpdsp_stick* stick, float x, float y, float dt_s,
                                      gpdsp_stick_output* out) {
    auto* e = open<dsp::StickProcessor>(stick);
    if (e == nullptr || out == nullptr) return GPDSP_INVALID_ARG;
    dsp::StickOutput o{};
    e->processNorm(x, y, dt_s, o);
    convert(*out, o);
    return GPDSP_OK;
}

gpdsp_status gpdsp_stick_process_u8(gpdsp_stick* stick, uint8_t rx, uint8_t ry, float dt_s,
                                    gpdsp_stick_output* out) {
    auto* e = open<dsp::StickProcessor>(stick);
    if (e == nullptr || out == nullptr) return GPDSP_INVALID_ARG;
    dsp::StickOutput o{};
    e->processU8(rx, ry, dt_s, o);
    convert(*out, o);
    return GPDSP_OK;
}

gpdsp_status gpdsp_stick_process_u16(gpdsp_stick* stick, uint16_t rx, uint16_t ry, float dt_s,
                                     gpdsp_stick_output* out) {
    auto* e = open<dsp::StickProcessor>(stick);
    if (e == nullptr || out == nullptr) return GPDSP_INVALID_ARG;
    dsp::StickOutput o{};
    e->processU16(rx, ry, dt_s, o);
    convert(*out, o);
    return GPDSP_OK;
}

gpdsp_status gpdsp_stick_process_s16(gpdsp_stick* stick, int16_t rx, int16_t ry, float dt_s,
                                     gpdsp_stick_output* out) {
    auto* e = open<dsp::StickProcessor>(stick);
    if (e == nullptr || out == nullptr) return GPDSP_INVALID_ARG;
    dsp::StickOutput o{};
    e->processS16(rx, ry, dt_s, o);
    convert(*out, o);
    return GPDSP_OK;
}

void gpdsp_trigger_config_default(gpdsp_trigger_config* cfg) {
    writeDefault<gpdsp_trigger_config, dsp::TriggerConfig>(cfg);
}

gpdsp_status gpdsp_trigger_init(gpdsp_trigger* trigger, const gpdsp_trigger_config* cfg) {
    return create<dsp::TriggerProcessor, dsp::TriggerConfig>(trigger, cfg);
}

gpdsp_status gpdsp_trigger_reset(gpdsp_trigger* trigger) {
    auto* e = open<dsp::TriggerProcessor>(trigger);
    if (e == nullptr) return GPDSP_INVALID_ARG;
    e->reset();
    return GPDSP_OK;
}

gpdsp_status gpdsp_trigger_process_norm(gpdsp_trigger* trigger, float travel, gpdsp_trigger_output* out) {
    auto* e = open<dsp::TriggerProcessor>(trigger);
    if (e == nullptr || out == nullptr) return GPDSP_INVALID_ARG;
    dsp::TriggerOutput o{};
    e->processNorm(travel, o);
    convert(*out, o);
    return GPDSP_OK;
}

gpdsp_status gpdsp_trigger_process_u8(gpdsp_trigger* trigger, uint8_t raw, gpdsp_trigger_output* out) {
    auto* e = open<dsp::TriggerProcessor>(trigger);
    if (e == nullptr || out == nullptr) return GPDSP_INVALID_ARG;
    dsp::TriggerOutput o{};
    e->processU8(raw, o);
    convert(*out, o);
    return GPDSP_OK;
}

gpdsp_status gpdsp_trigger_process_u16(gpdsp_trigger* trigger, uint16_t raw, gpdsp_trigger_output* out) {
    auto* e = open<dsp::TriggerProcessor>(trigger);
    if (e == nullptr || out == nullptr) return GPDSP_INVALID_ARG;
    dsp::TriggerOutput o{};
    e->processU16(raw, o);
    convert(*out, o);
    return GPDSP_OK;
}

// ---- Haptics ---------------------------------------------------------------------------------------

void gpdsp_vibration_command_default(gpdsp_vibration_command* cmd) {
    writeDefault<gpdsp_vibration_command, dsp::VibrationCommand>(cmd);
}

void gpdsp_haptics_config_default(gpdsp_haptics_config* cfg) {
    writeDefault<gpdsp_haptics_config, dsp::HapticsConfig>(cfg);
}

gpdsp_status gpdsp_haptics_init(gpdsp_haptics* haptics, const gpdsp_haptics_config* cfg) {
    return create<dsp::HapticsEngine, dsp::HapticsConfig>(haptics, cfg);
}

gpdsp_status gpdsp_haptics_reset(gpdsp_haptics* haptics) {
    auto* e = open<dsp::HapticsEngine>(haptics);
    if (e == nullptr) return GPDSP_INVALID_ARG;
    e->reset();
    return GPDSP_OK;
}

gpdsp_status gpdsp_haptics_update(gpdsp_haptics* haptics, const gpdsp_vibration_command* cmd, float dt_s,
                                  gpdsp_haptics_output* out) {
    auto* e = open<dsp::HapticsEngine>(haptics);
    if (e == nullptr || cmd == nullptr || out == nullptr) return GPDSP_INVALID_ARG;
    dsp::HapticsOutput o{};
    e->update(converted<dsp::VibrationCommand>(*cmd), dt_s, o);
    convert(*out, o);
    return GPDSP_OK;
}

void gpdsp_adaptive_trigger_params_default(gpdsp_adaptive_trigger_params* params) {
    writeDefault<gpdsp_adaptive_trigger_params, dsp::AdaptiveTriggerParams>(params);
}

gpdsp_status gpdsp_encode_adaptive_trigger(const gpdsp_adaptive_trigger_params* params,
                                           const gpdsp_vibration_command* live, float dt_s,
                                           gpdsp_adaptive_trigger_state* state,
                                           uint8_t out[GPDSP_ADAPTIVE_TRIGGER_BLOCK_SIZE]) {
    if (params == nullptr || out == nullptr) return GPDSP_INVALID_ARG;
    if (params->mode == GPDSP_TRIGGER_HAPTIC_SYNCED_RECOIL && (live == nullptr || state == nullptr))
        return GPDSP_INVALID_ARG;
    const auto cmd = live != nullptr ? converted<dsp::VibrationCommand>(*live) : dsp::VibrationCommand{};
    auto st = state != nullptr ? converted<dsp::AdaptiveTriggerState>(*state) : dsp::AdaptiveTriggerState{};
    uint8_t block[dsp::kAdaptiveTriggerBlockSize];
    const dsp::Status s = dsp::encodeAdaptiveTriggerEffect(converted<dsp::AdaptiveTriggerParams>(*params), cmd,
                                                           dt_s, st, block);
    if (state != nullptr) convert(*state, st);
    __builtin_memcpy(out, block, sizeof(block));
    return toC(s);
}

// ---- Trackpad --------------------------------------------------------------------------------------

void gpdsp_trackpad_config_default(gpdsp_trackpad_config* cfg) {
    writeDefault<gpdsp_trackpad_config, dsp::TrackpadConfig>(cfg);
}

gpdsp_status gpdsp_trackpad_init(gpdsp_trackpad* pad, const gpdsp_trackpad_config* cfg) {
    return create<dsp::TrackpadEngine, dsp::TrackpadConfig>(pad, cfg);
}

gpdsp_status gpdsp_trackpad_reset(gpdsp_trackpad* pad) {
    auto* e = open<dsp::TrackpadEngine>(pad);
    if (e == nullptr) return GPDSP_INVALID_ARG;
    e->reset();
    return GPDSP_OK;
}

gpdsp_status gpdsp_trackpad_update(gpdsp_trackpad* pad, const gpdsp_touch_point* touches, size_t count,
                                   float dt_s, gpdsp_trackpad_output* out) {
    auto* e = open<dsp::TrackpadEngine>(pad);
    if (e == nullptr || out == nullptr || (touches == nullptr && count != 0u)) return GPDSP_INVALID_ARG;
    // The engine looks at the first two active touches only; gather them so any count works.
    dsp::TouchPoint active[2]{};
    size_t n = 0u;
    for (size_t i = 0; i < count && n < 2u; ++i)
        if (touches[i].active && __builtin_isfinite(touches[i].x) && __builtin_isfinite(touches[i].y))
            convert(active[n++], touches[i]);
    dsp::TrackpadOutput o{};
    e->update(active, n, dt_s, o);
    convert(*out, o);
    return GPDSP_OK;
}

} // extern "C"
