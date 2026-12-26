// SPDX-License-Identifier: MIT
// Frequency-aware rumble synthesis for ERM / Xbox / voice-coil / LRA actuators, and DualSense adaptive
// trigger effect encoding.

#pragma once

#include "gamepad_dsp_spec.hpp"

namespace gamepad::dsp {

struct HapticsConfig {
    ActuatorKind actuator = ActuatorKind::DualErm;
    float strength          = 1.0f;   // 0 .. 1 master gain
    float perceptual_gamma  = 0.65f;  // Amplitude exponent; below 1 lifts quiet textures
    float crossover_hz      = 180.0f; // Heavy/light split (4th-order slope)
    // ERM actuators (DualErm, XboxFourMotor) only:
    float erm_min_drive       = 0.14f;  // Drive needed to keep a motor turning
    float erm_kick_boost      = 0.45f;  // Extra drive when starting from rest
    float erm_kick_duration_s = 0.022f;
    float attack_tau_s  = 0.004f;
    float release_tau_s = 0.028f;
    float trigger_hf_gain = 0.85f; // Xbox impulse triggers: > 200 Hz content and onsets
};

struct HapticsOutput {
    DualMotorOut     dual_motor{};
    XboxFourMotorOut xbox_four{};
    LraPulseOut      lra_pulse{}; // left = low band, right = high band
    float perceived_energy = 0.0f; // 0 .. 1
    bool  kick_active      = false;
};

// One instance per controller. All output formats are produced on every update; `actuator` decides
// whether ERM stiction compensation is applied to them.
class HapticsEngine {
public:
    void init(const HapticsConfig& cfg) noexcept; // Sanitises cfg, then reset()
    void reset() noexcept;
    // dt_s is the time until the next update; lra_pulse counts are the pulses to play in it.
    void update(const VibrationCommand& cmd, float dt_s, HapticsOutput& out) noexcept;

    const HapticsConfig& config() const noexcept { return cfg_; }

private:
    HapticsConfig cfg_{};
    float drive_[2]    = {0.0f, 0.0f}; // Heavy / light envelopes
    float band_[2]     = {0.0f, 0.0f}; // Low / high command band envelopes (LRA)
    float freq_[2]     = {160.0f, 320.0f}; // Last audible frequency per band
    float phase_[2]    = {0.0f, 0.0f}; // Fractional LRA pulses carried over
    float kick_left_s_[2] = {0.0f, 0.0f};
    float kick_gain_[2]   = {0.0f, 0.0f};
    bool  spinning_[2]    = {false, false};
    float hf_        = 0.0f;
    float transient_ = 0.0f;
    float last_loudness_ = 0.0f;
};

// Parameters of one adaptive trigger. Positions are fractions of trigger travel. Values out of range are
// clamped to what the effect accepts; strength <= 0 (or non-finite) always encodes Off.
struct AdaptiveTriggerParams {
    AdaptiveTriggerMode mode = AdaptiveTriggerMode::Off;
    float start        = 0.25f; // Where the effect begins
    float end          = 0.60f; // Where it ends (WeaponTwoStage, BowTension, MachineVibration)
    float strength     = 0.70f;
    float snap         = 0.70f; // BowTension: snap-back force
    float frequency_hz = 12.0f; // MachineVibration: cycle rate
};

// Hysteresis memory for HapticSyncedRecoil; one per trigger, zero-initialised.
struct AdaptiveTriggerState {
    float   quiet_s   = 0.0f;
    uint8_t frequency = 0u; // Encoded values currently playing
    uint8_t amplitude = 0u;
    bool    vibrating = false;
};

// Writes mode byte + 10 parameter bytes.
//
//   mode                  opcode  parameters
//   Off                   0x05    -
//   ContinuousResistance  0x01    start position, force                       (0..255 each)
//   SectionClick          0x02    start, end (short fixed section), force
//   WeaponTwoStage        0x02    start, end (at most 100 counts apart), force
//   BowTension            0x22    zone mask (start | end), force | snap << 3
//   MachineVibration      0x23    zone mask, beat pattern, frequency (firmware has no force field here)
//   HapticSyncedRecoil    0x06    frequency, amplitude (0..63), start position; 0x05 while silent
//
// `live` and `state` matter to HapticSyncedRecoil only. An unknown mode encodes Off and returns
// InvalidArg.
Status encodeAdaptiveTriggerEffect(const AdaptiveTriggerParams& params, const VibrationCommand& live,
                                   float dt_s, AdaptiveTriggerState& state,
                                   uint8_t (&out)[kAdaptiveTriggerBlockSize]) noexcept;

// Convenience overload for the static modes. HapticSyncedRecoil encodes Off here.
Status encodeAdaptiveTriggerEffect(const AdaptiveTriggerParams& params,
                                   uint8_t (&out)[kAdaptiveTriggerBlockSize]) noexcept;

} // namespace gamepad::dsp
