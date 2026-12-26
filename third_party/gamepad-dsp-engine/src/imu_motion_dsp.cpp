// SPDX-License-Identifier: MIT
#include "imu_motion_dsp.hpp"

#include "dsp_common.hpp"

namespace gamepad::dsp {

using namespace detail;

// ---------------------------------------------------------------------------------------------
// Factory calibration
// ---------------------------------------------------------------------------------------------

namespace {

constexpr uint8_t kFeatureCrcSeed = 0xA3u;

int32_t readS16(const uint8_t* p) noexcept {
    const uint32_t v = static_cast<uint32_t>(p[0]) | (static_cast<uint32_t>(p[1]) << 8);
    return static_cast<int32_t>(v ^ 0x8000u) - 0x8000;
}

uint32_t readU32(const uint8_t* p) noexcept {
    return static_cast<uint32_t>(p[0]) | (static_cast<uint32_t>(p[1]) << 8) |
           (static_cast<uint32_t>(p[2]) << 16) | (static_cast<uint32_t>(p[3]) << 24);
}

uint32_t crc32Byte(uint32_t crc, uint8_t byte) noexcept {
    static constexpr uint32_t kNibble[16] = {
        0x00000000u, 0x1DB71064u, 0x3B6E20C8u, 0x26D930ACu, 0x76DC4190u, 0x6B6B51F4u,
        0x4DB26158u, 0x5005713Cu, 0xEDB88320u, 0xF00F9344u, 0xD6D6A3E8u, 0xCB61B38Cu,
        0x9B64C2B0u, 0x86D3D2D4u, 0xA00AE278u, 0xBDBDF21Cu};
    crc ^= byte;
    crc = (crc >> 4) ^ kNibble[crc & 15u];
    return (crc >> 4) ^ kNibble[crc & 15u];
}

// CRC-32 (IEEE) over the seed byte followed by the first 37 report bytes.
bool featureCrcOk(const uint8_t* report) noexcept {
    uint32_t crc = crc32Byte(0xFFFFFFFFu, kFeatureCrcSeed);
    for (size_t i = 0; i < 37u; ++i) crc = crc32Byte(crc, report[i]);
    return ~crc == readU32(report + 37);
}

// Accept a scale within a factor of 4 of nominal; every genuine controller is within a few percent.
bool plausibleScale(float scale, float nominal) noexcept {
    return scale > nominal * 0.25f && scale < nominal * 4.0f;
}

// Offsets of the plus/minus references of [pitch, yaw, roll].
struct GyroLayout {
    uint8_t plus[3];
    uint8_t minus[3];
};
constexpr GyroLayout kPaired{{7, 11, 15}, {9, 13, 17}};
constexpr GyroLayout kInterleaved{{7, 9, 11}, {13, 15, 17}};

Status decodeCalibration(const uint8_t* r, const GyroLayout& layout, ImuCalibration& out) noexcept {
    constexpr float kMaxGyroBiasLsb = 2048.0f;  // 128 deg/s
    constexpr float kMaxAccelBiasLsb = 4096.0f; // 0.5 g
    ImuCalibration cal{};

    // hid-playstation.c reports raw * (speed_2x * 1024) / denom in units of 1/1024 deg/s; the 1024 is
    // its output resolution and cancels, leaving speed_2x / denom deg/s per LSB.
    const int32_t speed_2x = readS16(r + 19) + readS16(r + 21);
    if (speed_2x <= 0) return Status::InvalidData;
    for (size_t i = 0; i < 3u; ++i) {
        const int32_t denom = readS16(r + layout.plus[i]) - readS16(r + layout.minus[i]);
        if (denom <= 0) return Status::InvalidData;
        cal.gyro_bias_raw[i] = static_cast<float>(readS16(r + 1 + 2 * i));
        cal.gyro_scale_rps[i] =
            static_cast<float>(speed_2x) / (static_cast<float>(denom) * 360.0f);
        if (!plausibleScale(cal.gyro_scale_rps[i], kDefaultGyroScaleRevPerSec) ||
            fm::fabsf(cal.gyro_bias_raw[i]) > kMaxGyroBiasLsb)
            return Status::InvalidData;
    }
    for (size_t i = 0; i < 3u; ++i) {
        const int32_t plus = readS16(r + 23 + 4 * i), minus = readS16(r + 25 + 4 * i);
        if (plus - minus <= 0) return Status::InvalidData;
        cal.accel_bias_raw[i] = 0.5f * static_cast<float>(plus + minus);
        cal.accel_scale_g[i] = 2.0f / static_cast<float>(plus - minus);
        if (!plausibleScale(cal.accel_scale_g[i], 1.0f / kDefaultAccelLsbPerG) ||
            fm::fabsf(cal.accel_bias_raw[i]) > kMaxAccelBiasLsb)
            return Status::InvalidData;
    }
    cal.valid = true;
    out = cal;
    return Status::Ok;
}

Status parseCalibration(const uint8_t* report, size_t len, uint8_t report_id, bool check_crc,
                        const GyroLayout& layout, ImuCalibration& out) noexcept {
    out = ImuCalibration{};
    if (report == nullptr || len < (check_crc ? 41u : 37u)) return Status::InvalidArg;
    if (report[0] != report_id) return Status::InvalidData;
    if (check_crc && !featureCrcOk(report)) return Status::BadChecksum;
    return decodeCalibration(report, layout, out);
}

} // namespace

Status parseDualSenseImuCalibration(const uint8_t* report, size_t len, bool verify_bt_crc32,
                                    ImuCalibration& out) noexcept {
    return parseCalibration(report, len, 0x05u, verify_bt_crc32, kPaired, out);
}

Status parseDualShock4ImuCalibration(const uint8_t* report, size_t len, bool is_bluetooth,
                                     ImuCalibration& out) noexcept {
    return parseCalibration(report, len, is_bluetooth ? 0x05u : 0x02u, is_bluetooth,
                            is_bluetooth ? kInterleaved : kPaired, out);
}

// ---------------------------------------------------------------------------------------------
// Motion engine
// ---------------------------------------------------------------------------------------------

namespace {

constexpr float kRpsToDps = 360.0f;
constexpr float kMaxGyroRps = 20.0f; // 7200 deg/s, beyond any controller gyro
constexpr float kMaxAccelG = 64.0f;

// Largest zero-rate offset accepted as sensor bias. A steadier but faster signal is real rotation.
constexpr float kMaxBiasDps = 12.0f;
constexpr float kStillReportSec = 0.1f;   // Quiet time before is_stationary is reported
constexpr float kProvisionalSec = 0.15f;  // Quiet time before a first, provisional bias is applied
constexpr float kTrackHoldSec = 0.25f;    // Quiet time before thermal tracking runs
// Once converged, thermal tracking only follows small errors, so slow deliberate aiming is not
// absorbed. Larger errors must look like a motionless sensor for several seconds.
constexpr float kTrackGateFrac = 0.35f;
constexpr float kReacquireRmsFrac = 0.2f;
constexpr float kReacquireDoneFrac = 0.02f;
constexpr float kReacquireNearSec = 3.0f;
constexpr float kReacquireFarSec = 6.0f;

constexpr float kMaxIntegralRad = 0.05f; // Mahony integral limit, rad/s

bool loadVector(const float* in, float limit, float (&v)[3]) noexcept {
    const bool ok = fm::isfinite(in[0]) && fm::isfinite(in[1]) && fm::isfinite(in[2]);
    for (size_t i = 0; i < 3u; ++i) v[i] = ok ? fm::clampf(in[i], -limit, limit) : 0.0f;
    return ok;
}

float distance3(const float (&a)[3], const float (&b)[3]) noexcept {
    const float d[3] = {a[0] - b[0], a[1] - b[1], a[2] - b[2]};
    return fm::length3(d);
}

// World "up" expressed in the controller frame.
void upFromQuat(const float (&q)[4], float (&up)[3]) noexcept {
    up[0] = 2.0f * (q[1] * q[3] - q[0] * q[2]);
    up[1] = 2.0f * (q[2] * q[3] + q[0] * q[1]);
    up[2] = 1.0f - 2.0f * (q[1] * q[1] + q[2] * q[2]);
    const float n = fm::length3(up);
    for (float& u : up) u /= n; // n is 1 to rounding for a unit quaternion
}

void normalizeQuat(float (&q)[4]) noexcept {
    double sq = 0.0;
    for (float v : q) sq += static_cast<double>(v) * static_cast<double>(v);
    if (!(sq > 1e-12)) {
        q[0] = 1.0f;
        q[1] = q[2] = q[3] = 0.0f;
        return;
    }
    const double inv = 1.0 / fm::sqrtPositive(sq);
    for (float& v : q) v = static_cast<float>(static_cast<double>(v) * inv);
}

// Resolves the controller-frame rate [pitch, roll, yaw] in the requested yaw space.
void toYawSpace(YawSpace space, const float (&up)[3], float (&w)[3]) noexcept {
    if (space == YawSpace::WorldSpace) {
        // Orthogonal split into yaw about gravity, pitch about the horizontal part of the right axis,
        // and roll about the horizontal axis perpendicular to both.
        const float yaw = w[0] * up[0] + w[1] * up[1] + w[2] * up[2];
        const float right[3] = {1.0f - up[0] * up[0], -up[0] * up[1], -up[0] * up[2]};
        const float len = fm::length3(right);
        // With the controller stood on its side "right" is vertical and pitch is undefined: fade out.
        const float inv = 1.0f / fm::maxf(len, 0.125f);
        const float r[3] = {right[0] * inv, right[1] * inv, right[2] * inv};
        const float f[3] = {up[1] * r[2] - up[2] * r[1], up[2] * r[0] - up[0] * r[2],
                            up[0] * r[1] - up[1] * r[0]};
        const float pitch = w[0] * r[0] + w[1] * r[1] + w[2] * r[2];
        const float roll = w[0] * f[0] + w[1] * f[1] + w[2] * f[2];
        w[0] = pitch;
        w[1] = roll;
        w[2] = yaw;
    } else if (space == YawSpace::PlayerSpace) {
        // Pitch stays local. Roll and yaw merge into one turning axis whose sign comes from gravity;
        // the relax factor keeps full speed up to 45 degrees away from the exact axis.
        constexpr float kRelax = 1.41421356f;
        const float world = w[1] * up[1] + w[2] * up[2];
        const float turn = fm::minf(fm::fabsf(world) * kRelax, fm::hypotf(w[1], w[2]));
        w[1] = 0.0f;
        w[2] = fm::copysignf(turn, world);
    }
}

} // namespace

void ImuMotionEngine::init(const ImuConfig& in) noexcept {
    const ImuConfig def{};
    ImuConfig c = in;
    c.stationary_gyro_thresh_dps =
        sane(in.stationary_gyro_thresh_dps, 0.05f, 20.0f, def.stationary_gyro_thresh_dps);
    c.stationary_accel_tol_g = sane(in.stationary_accel_tol_g, 0.005f, 0.5f, def.stationary_accel_tol_g);
    c.bias_converge_sec = sane(in.bias_converge_sec, 0.05f, 30.0f, def.bias_converge_sec);
    c.bias_track_tau_sec = sane(in.bias_track_tau_sec, 0.1f, 3600.0f, def.bias_track_tau_sec);
    c.min_cutoff_hz = sane(in.min_cutoff_hz, 0.01f, 1000.0f, def.min_cutoff_hz);
    c.beta = sane(in.beta, 0.0f, 100.0f, def.beta);
    c.d_cutoff_hz = sane(in.d_cutoff_hz, 0.01f, 1000.0f, def.d_cutoff_hz);
    c.tightening_thresh_dps = sane(in.tightening_thresh_dps, 0.0f, 50.0f, def.tightening_thresh_dps);
    c.sensitivity = sane(in.sensitivity, 0.1f, 5.0f, def.sensitivity);
    c.accel_curve_gain = sane(in.accel_curve_gain, 0.0f, 10.0f, def.accel_curve_gain);
    c.accel_curve_low_dps = sane(in.accel_curve_low_dps, 0.0f, 2000.0f, def.accel_curve_low_dps);
    c.accel_curve_high_dps = fm::maxf(sane(in.accel_curve_high_dps, 0.0f, 4000.0f, def.accel_curve_high_dps),
                                      c.accel_curve_low_dps + 1.0f);
    c.mahony_kp = sane(in.mahony_kp, 0.0f, 50.0f, def.mahony_kp);
    c.mahony_ki = sane(in.mahony_ki, 0.0f, 10.0f, def.mahony_ki);
    if (static_cast<uint8_t>(in.yaw_space) > static_cast<uint8_t>(YawSpace::PlayerSpace))
        c.yaw_space = YawSpace::Local;
    c.clutch_ramp_sec = sane(in.clutch_ramp_sec, 0.0f, 1.0f, def.clutch_ramp_sec);
    cfg_ = c;
    reset();
}

void ImuMotionEngine::reset() noexcept {
    const ImuConfig keep = cfg_;
    *this = ImuMotionEngine{};
    cfg_ = keep;
}

void ImuMotionEngine::resetAngles() noexcept { angle_[0] = angle_[1] = angle_[2] = 0.0; }

void ImuMotionEngine::recalibrateBias() noexcept {
    converged_ = false;
    recal_request_ = true;
    still_age_ = 0.0f;
}

// Maintains a window over which both sensors were quiet, and turns its mean into a bias estimate.
// The gyro test is on *fluctuation*, because the absolute rate at rest is the unknown bias itself.
void ImuMotionEngine::trackBias(const float (&accel)[3], bool accel_ok, const float (&gyro)[3],
                                bool gyro_ok, float dt) noexcept {
    const float thresh = cfg_.stationary_gyro_thresh_dps;
    stationary_ = false;

    if (!gyro_ok || !accel_ok ||
        fm::fabsf(fm::length3(accel) - 1.0f) >= cfg_.stationary_accel_tol_g) {
        still_age_ = 0.0f;
        return;
    }
    float dev = still_age_ > 0.0f ? distance3(gyro, still_gyro_) * kRpsToDps : 0.0f;
    if (still_age_ > 0.0f &&
        (dev >= thresh || distance3(accel, still_accel_) >= cfg_.stationary_accel_tol_g)) {
        still_age_ = 0.0f; // Moved: this sample starts a new window
        dev = 0.0f;
    }
    if (still_age_ == 0.0f) {
        still_var_ = 0.0f;
        reacquiring_ = false;
    }

    // Running mean that turns into an exponential one after bias_converge_sec.
    still_age_ = fm::minf(still_age_ + dt, 60.0f);
    const float a = dt / fm::minf(still_age_, fm::maxf(cfg_.bias_converge_sec, dt));
    for (size_t i = 0; i < 3u; ++i) {
        still_gyro_[i] += a * (gyro[i] - still_gyro_[i]);
        still_accel_[i] += a * (accel[i] - still_accel_[i]);
    }
    still_var_ += a * (dev * dev - still_var_);

    const float mean_dps = fm::length3(still_gyro_) * kRpsToDps;
    const float error_dps = distance3(still_gyro_, bias_) * kRpsToDps;
    const bool plausible = mean_dps < kMaxBiasDps;
    // With tracking off and no request pending the current bias is the reference, whatever it is.
    const bool learning = !converged_ && (cfg_.auto_bias_calibration || recal_request_);
    stationary_ = still_age_ >= kStillReportSec && (learning ? plausible : error_dps < thresh);
    if (!plausible) return;

    if (learning) {
        if (still_age_ >= cfg_.bias_converge_sec) {
            converged_ = true;
            recal_request_ = false;
        }
        if (converged_ || (still_age_ >= kProvisionalSec && !recal_request_))
            for (size_t i = 0; i < 3u; ++i) bias_[i] = still_gyro_[i];
        return;
    }
    if (!cfg_.auto_bias_calibration || still_age_ < kTrackHoldSec) return;

    // Once started, re-learning runs until the error is gone, not just until it is back inside the gate.
    if (error_dps >= kTrackGateFrac * thresh) {
        const float rms_limit = kReacquireRmsFrac * thresh;
        const float need = error_dps < 1.5f * thresh ? kReacquireNearSec : kReacquireFarSec;
        if (still_age_ >= need && still_var_ < rms_limit * rms_limit) reacquiring_ = true;
        if (!reacquiring_) return;
    } else if (error_dps < kReacquireDoneFrac * thresh) {
        reacquiring_ = false;
    }
    const float k = poleAlpha(dt, reacquiring_ ? cfg_.bias_converge_sec : cfg_.bias_track_tau_sec);
    for (size_t i = 0; i < 3u; ++i) bias_[i] += k * (still_gyro_[i] - bias_[i]);
}

// Mahony complementary filter; `rate` is the bias-corrected body rate in rad/s.
void ImuMotionEngine::updateOrientation(const float (&accel)[3], bool accel_ok,
                                        const float (&rate)[3], float dt) noexcept {
    const float mag = fm::length3(accel);
    // Accelerometer trust falls off as the reading departs from 1 g.
    const float trust = accel_ok ? fm::clamp01(1.0f - 2.0f * fm::fabsf(mag - 1.0f)) : 0.0f;
    float w[3] = {rate[0], rate[1], rate[2]};

    if (trust > 0.0f) {
        const float a[3] = {accel[0] / mag, accel[1] / mag, accel[2] / mag};
        if (!oriented_) {
            // Shortest rotation taking the measured up vector to world z: no start-up transient.
            quat_[0] = 1.0f + a[2];
            quat_[1] = a[1];
            quat_[2] = -a[0];
            quat_[3] = 0.0f;
            if (quat_[0] < 1e-3f) { // Upside down: any horizontal axis will do
                quat_[0] = 0.0f;
                quat_[1] = 1.0f;
                quat_[2] = 0.0f;
            }
            normalizeQuat(quat_);
            oriented_ = true;
        }
        float up[3];
        upFromQuat(quat_, up);
        const float e[3] = {a[1] * up[2] - a[2] * up[1], a[2] * up[0] - a[0] * up[2],
                            a[0] * up[1] - a[1] * up[0]};
        for (size_t i = 0; i < 3u; ++i) {
            integral_[i] = fm::clampf(integral_[i] + cfg_.mahony_ki * trust * e[i] * dt,
                                      -kMaxIntegralRad, kMaxIntegralRad);
            w[i] += cfg_.mahony_kp * trust * e[i];
        }
    }
    for (size_t i = 0; i < 3u; ++i) w[i] += integral_[i];

    // Exact rotation by w*dt, so fast spins do not lose angle to linearisation.
    const float speed = fm::length3(w);
    const float half = 0.5f * speed * dt;
    const float s = speed > 1e-9f ? fm::sinf(half) / speed : 0.5f * dt;
    const float c = fm::cosf(half);
    const float x = w[0] * s, y = w[1] * s, z = w[2] * s;
    float q[4] = {quat_[0] * c - quat_[1] * x - quat_[2] * y - quat_[3] * z,
                  quat_[0] * x + quat_[1] * c + quat_[2] * z - quat_[3] * y,
                  quat_[0] * y - quat_[1] * z + quat_[2] * c + quat_[3] * x,
                  quat_[0] * z + quat_[1] * y - quat_[2] * x + quat_[3] * c};
    normalizeQuat(q);
    for (size_t i = 0; i < 4u; ++i) quat_[i] = q[i];
}

void ImuMotionEngine::update(const float accel_g[3], const float gyro_rps[3], float dt_s,
                             bool clutch_active, ImuOutput& out) noexcept {
    const float dt = sanitizeDt(dt_s);
    float accel[3], gyro[3];
    const bool accel_ok = loadVector(accel_g, kMaxAccelG, accel);
    const bool gyro_ok = loadVector(gyro_rps, kMaxGyroRps, gyro);
    if (accel_ok)
        for (size_t i = 0; i < 3u; ++i) accel_[i] = accel[i];

    trackBias(accel, accel_ok, gyro, gyro_ok, dt);

    float rate_dps[3], rate_rad[3];
    for (size_t i = 0; i < 3u; ++i) {
        const float rps = gyro_ok ? gyro[i] - bias_[i] : 0.0f;
        rate_dps[i] = rps * kRpsToDps;
        rate_rad[i] = rps * kRevToRadF;
    }
    updateOrientation(accel, accel_ok, rate_rad, dt);

    if (cfg_.enable_one_euro) {
        oneEuroStep(rate_dps, dt, cfg_.min_cutoff_hz, cfg_.beta, cfg_.d_cutoff_hz, 1.0f, rate_f_,
                    rate_d_, rate_primed_);
    } else {
        for (size_t i = 0; i < 3u; ++i) rate_f_[i] = rate_dps[i];
    }

    // Gains depend on the vector length only, so they never change the direction of motion.
    const float speed = fm::length3(rate_f_);
    float gain = cfg_.sensitivity;
    if (speed < cfg_.tightening_thresh_dps) {
        // Output speed = T * u^2 (2 - u): cubic, zero slope at rest, slope 1 where it rejoins 1:1.
        const float u = speed / cfg_.tightening_thresh_dps;
        gain *= u * (2.0f - u);
    }
    if (cfg_.accel_curve_gain > 0.0f) {
        const float t = (speed - cfg_.accel_curve_low_dps) /
                        (cfg_.accel_curve_high_dps - cfg_.accel_curve_low_dps);
        gain *= 1.0f + cfg_.accel_curve_gain * fm::smooth01(t);
    }

    const float target = clutch_active ? 1.0f : 0.0f;
    if (!clutch_primed_ || cfg_.clutch_ramp_sec <= 0.0f) {
        clutch_pos_ = target;
        clutch_primed_ = true;
    } else {
        const float step = dt / cfg_.clutch_ramp_sec;
        clutch_pos_ += fm::clampf(target - clutch_pos_, -step, step);
    }
    const float clutch = fm::smooth01(clutch_pos_);
    gain *= clutch;

    float up[3];
    upFromQuat(quat_, up);
    float w[3] = {rate_f_[0], rate_f_[1], rate_f_[2]};
    toYawSpace(cfg_.yaw_space, up, w);

    for (size_t i = 0; i < 3u; ++i) {
        const float rps = w[i] * gain * (1.0f / kRpsToDps);
        angle_[i] += static_cast<double>(rps) * static_cast<double>(dt);
        out.accel_g[i] = accel_[i];
        out.gyro_raw_rps[i] = gyro[i];
        out.gyro_filtered_rps[i] = rps;
        out.angle_rev[i] = static_cast<float>(angle_[i]);
        out.gravity[i] = -up[i];
        out.gyro_bias_rps[i] = bias_[i];
    }
    for (size_t i = 0; i < 4u; ++i) out.quat[i] = quat_[i];
    out.is_stationary = stationary_;
    out.bias_converged = converged_;
    out.clutch_gain = clutch;
}

void ImuMotionEngine::updateRaw(const ImuCalibration& cal, const int16_t accel_raw[3],
                                const int16_t gyro_raw[3], float dt_s, bool clutch_active,
                                ImuOutput& out) noexcept {
    float a[3], g[3];
    for (size_t i = 0; i < 3u; ++i) {
        a[i] = (static_cast<float>(accel_raw[i]) - cal.accel_bias_raw[i]) * cal.accel_scale_g[i];
        g[i] = (static_cast<float>(gyro_raw[i]) - cal.gyro_bias_raw[i]) * cal.gyro_scale_rps[i];
    }
    // HID (x right, y up, z to the player) -> controller frame (x right, y forward, z up).
    const float accel[3] = {a[0], -a[2], a[1]};
    const float gyro[3] = {g[0], -g[2], g[1]};
    update(accel, gyro, dt_s, clutch_active, out);
}

} // namespace gamepad::dsp
