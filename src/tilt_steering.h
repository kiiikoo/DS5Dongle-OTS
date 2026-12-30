#pragma once

#include <cstdint>

struct USBGetStateData;

// Upright steering-wheel motion steering (GT7-style absolute angle -> LeftStickX).
//
// Designed for holding the DualSense upright facing the player like a wheel
// (USB-C port up, touchpad facing player), while remaining mathematically valid
// across tilted grips from flat (0 deg) through 45 deg to upright (90 deg):
//   - Tilt-compensated gravity vector gives a drift-free absolute angle.
//   - Complementary filter blends DualSense gyro angular velocity for fast,
//     low-latency turn-in and shock/kerb rejection.
//   - Over-90-deg lock latch keeps full lock pinned when turning past 90 deg.
//   - Completely replaces report.LeftStickX (no accidental thumbstick steering).
//   - Zero button shortcuts bound.
//   - Pure single-precision float (matches BL616 E907 FPU, no double calls).

struct TiltSteeringConfig {
    bool enabled = true;
    bool invert = false;
    float max_angle_deg = 90.0f;    // GT7 standard: +-90 deg = full lock
    float deadzone_deg = 1.5f;      // Small center deadzone against hand tremor
    float gamma = 1.0f;             // 1.0 = linear 1:1 response
    float filter_alpha = 0.96f;     // Complementary filter weight on gyro (~96 ms tau @ 250 Hz)
    float shock_alpha = 0.995f;     // Weight on gyro when |accel| deviates strongly from 1g
    float accel_1g_lsb = 8192.0f;   // DualSense accelerometer scale (hid-playstation.c)
    float accel_shock_lsb = 2400.0f;// Deviation from 1g treated as shock/vibration
    float min_gravity_lsb = 1000.0f;// Ignore gravity vector near free-fall
};

// Pure-state core so host unit tests can exercise the math directly.
class TiltSteeringFilter {
public:
    explicit TiltSteeringFilter(const TiltSteeringConfig& cfg = TiltSteeringConfig{})
        : cfg_(cfg) {}

    void reset();
    void set_enabled(bool enabled);
    bool enabled() const { return cfg_.enabled; }
    void update(const USBGetStateData& state);
    uint8_t left_stick_x() const { return stick_x_; }
    float angle_deg() const { return angle_deg_; }
    bool initialized() const { return initialized_; }
    const TiltSteeringConfig& config() const { return cfg_; }
    void set_config(const TiltSteeringConfig& cfg) { cfg_ = cfg; }

private:
    uint8_t map_angle_to_stick(float angle_deg) const;

    TiltSteeringConfig cfg_{};
    bool initialized_ = false;
    uint32_t last_timestamp_ = 0;
    float angle_deg_ = 0.0f;
    uint8_t stick_x_ = 128;
};

void tilt_steering_reset();
bool tilt_steering_is_enabled();
bool tilt_steering_toggle();
void tilt_steering_tick(const USBGetStateData& state);
void tilt_steering_filter_report(USBGetStateData& report);
