#include "tilt_steering.h"

#include <math.h>

#include "port/port_mem.h"
#include "utils.h"

namespace {

constexpr float kRadToDeg = 57.2957795f;
// DualSense raw HID gyro range is +-2000 deg/s over signed 16-bit (+-32768),
// i.e. 16.384 LSB / (deg/s) -> 0.06103515625 (deg/s) / LSB.
constexpr float kGyroDegPerSecPerLsb = 2000.0f / 32768.0f;
// DualSense SensorTimestamp ticks at 3 MHz (1/3 us per tick).
constexpr float kSensorTicksPerSec = 3000000.0f;
constexpr float kDefaultDtSec = 0.004f;  // 250 Hz BT report fallback
constexpr float kMinDtSec = 0.0005f;
constexpr float kMaxDtSec = 0.05f;
constexpr float kMinYzLsb = 200.0f;      // Guard against division by near-zero at +-90 deg
constexpr float kMaxTrackedDeg = 90.0f;

float clampf(float v, float lo, float hi) {
    return v < lo ? lo : (v > hi ? hi : v);
}

TiltSteeringFilter g_tilt_steering;

} // namespace

void TiltSteeringFilter::reset() {
    initialized_ = false;
    last_timestamp_ = 0;
    angle_deg_ = 0.0f;
    stick_x_ = 128;
}

void TiltSteeringFilter::set_enabled(bool enabled) {
    cfg_.enabled = enabled;
    reset();
}

uint8_t TiltSteeringFilter::map_angle_to_stick(float angle_deg) const {
    float deg = cfg_.invert ? -angle_deg : angle_deg;
    const float dz = cfg_.deadzone_deg;
    if (deg > dz) {
        deg -= dz;
    } else if (deg < -dz) {
        deg += dz;
    } else {
        return 128;
    }

    const float range = cfg_.max_angle_deg > 1.0f ? cfg_.max_angle_deg : 1.0f;
    const float usable = (range - dz) > 1.0f ? (range - dz) : range;
    float u = clampf(deg / usable, -1.0f, 1.0f);

    if (cfg_.gamma != 1.0f && cfg_.gamma > 0.01f) {
        const float mag = ::powf(::fabsf(u), cfg_.gamma);
        u = u < 0.0f ? -mag : mag;
    }

    if (u <= -1.0f) return 0;
    if (u >= 1.0f) return 255;

    const float scaled = 128.0f + u * 127.0f;
    const int rounded = static_cast<int>(scaled >= 0.0f ? (scaled + 0.5f) : (scaled - 0.5f));
    if (rounded < 0) return 0;
    if (rounded > 255) return 255;
    return static_cast<uint8_t>(rounded);
}

void TiltSteeringFilter::update(const USBGetStateData& state) {
    if (!cfg_.enabled) {
        stick_x_ = 128;
        return;
    }

    const float ax = static_cast<float>(state.AccelerometerX);
    const float ay = static_cast<float>(state.AccelerometerY);
    const float az = static_cast<float>(state.AccelerometerZ);
    const float acc_mag = ::sqrtf(ax * ax + ay * ay + az * az);

    // Note: in src/utils.h, the struct names at offsets 17 and 19 are swapped
    // relative to DS5 hardware axes verified by DS5Dongle-Studio & hid-playstation:
    //   offset 15 (AngularVelocityX): X-axis (pitch)
    //   offset 17 (AngularVelocityZ): Y-axis (face normal -> upright wheel spin!)
    //   offset 19 (AngularVelocityY): Z-axis (player->USB-C -> flat roll!)
    const float raw_wy = static_cast<float>(state.AngularVelocityZ);
    const float raw_wz = static_cast<float>(state.AngularVelocityY);

    const uint32_t ts = state.SensorTimestamp;
    float dt = kDefaultDtSec;
    if (initialized_) {
        const uint32_t delta_ticks = ts - last_timestamp_;
        const float candidate = static_cast<float>(delta_ticks) / kSensorTicksPerSec;
        if (candidate >= kMinDtSec && candidate <= kMaxDtSec) {
            dt = candidate;
        }
    }
    last_timestamp_ = ts;

    if (acc_mag < cfg_.min_gravity_lsb) {
        // Near free-fall: cannot trust gravity, keep previous state safely.
        return;
    }

    const float yz = ::sqrtf(ay * ay + az * az);
    // Hardware-verified DualSense sign: dropping the right grip yields ax < 0,
    // so -atan2f(ax, yz) is positive for steering RIGHT (LeftStickX > 128).
    float acc_deg = -::atan2f(ax, yz) * kRadToDeg;

    if (!initialized_) {
        angle_deg_ = clampf(acc_deg, -kMaxTrackedDeg, kMaxTrackedDeg);
        initialized_ = true;
        stick_x_ = map_angle_to_stick(angle_deg_);
        return;
    }

    // Over-90-deg lock latch: when twisting an upright wheel past +-90 deg,
    // gravity enters +Z while |ax| stays large, which would otherwise fold
    // atan2f(ax, sqrt(ay^2+az^2)) back toward 0 deg. Hold full lock on that side
    // until the player rotates back inside 90 deg.
    const bool over_90_lock =
        (az > 0.15f * acc_mag) &&
        (::fabsf(ax) > 0.25f * acc_mag) &&
        (::fabsf(angle_deg_) > 65.0f) &&
        ((angle_deg_ * (-ax)) > 0.0f);
    if (over_90_lock) {
        acc_deg = angle_deg_ >= 0.0f ? kMaxTrackedDeg : -kMaxTrackedDeg;
    }

    // Project gyro angular velocity onto the steering axis orthogonal to X and
    // gravity in the Y-Z plane:
    //   - flat    (gy_n = +1, gz_n =  0): rate = -raw_wz (offset 19)
    //   - upright (gy_n =  0, gz_n = -1): rate = -raw_wy (offset 17)
    //   - tilted  (45 deg etc.)         : smooth exact blend of both axes
    float pred_deg = angle_deg_;
    if (yz > kMinYzLsb) {
        const float gy_n = ay / yz;
        // Keep the Z sign upright while over-rotated past +-90 deg so the gyro
        // term does not reverse when az crosses from negative to positive.
        const float gz_eff = over_90_lock ? -::fabsf(az) : az;
        const float gz_n = gz_eff / yz;
        const float gyro_dps = (gz_n * raw_wy - gy_n * raw_wz) * kGyroDegPerSecPerLsb;
        pred_deg = clampf(angle_deg_ + gyro_dps * dt, -kMaxTrackedDeg, kMaxTrackedDeg);
    }

    const bool shock = ::fabsf(acc_mag - cfg_.accel_1g_lsb) > cfg_.accel_shock_lsb;
    const float alpha = shock ? cfg_.shock_alpha : cfg_.filter_alpha;
    angle_deg_ = clampf(alpha * pred_deg + (1.0f - alpha) * acc_deg,
                        -kMaxTrackedDeg, kMaxTrackedDeg);
    stick_x_ = map_angle_to_stick(angle_deg_);
}

void PORT_FAST_FUNC(tilt_steering_reset)() {
    g_tilt_steering.reset();
}

bool tilt_steering_is_enabled() {
    return g_tilt_steering.enabled();
}

bool tilt_steering_toggle() {
    const bool next = !g_tilt_steering.enabled();
    g_tilt_steering.set_enabled(next);
    return next;
}

void PORT_FAST_FUNC(tilt_steering_tick)(const USBGetStateData& state) {
    g_tilt_steering.update(state);
}

void PORT_FAST_FUNC(tilt_steering_filter_report)(USBGetStateData& report) {
    if (!g_tilt_steering.config().enabled) return;
    report.LeftStickX = g_tilt_steering.left_stick_x();
}
