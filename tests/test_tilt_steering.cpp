#include <cassert>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <initializer_list>

#include "../src/utils.h"
#include "../src/tilt_steering.h"

namespace {

constexpr float kPi = 3.14159265f;
constexpr float kDegToRad = kPi / 180.0f;
constexpr uint32_t kTicksPer4Ms = 12000; // 3 MHz * 0.004 s
constexpr float kLsbPerDegPerSec = 32768.0f / 2000.0f;

USBGetStateData make_upright(float steer_deg, float pitch_from_flat_deg, uint32_t ts,
                             float steer_rate_dps = 0.0f) {
    USBGetStateData s{};
    const float p = pitch_from_flat_deg * kDegToRad;
    const float r = steer_deg * kDegToRad;
    // Flat (p=0): g = (0, +1, 0). Upright (p=90): g = (0, 0, -1).
    // Turning wheel RIGHT (+r): g_x becomes negative (-sin r).
    const float g_yz = std::cos(r);
    s.AccelerometerX = static_cast<int16_t>(std::lround(-8192.0f * std::sin(r)));
    s.AccelerometerY = static_cast<int16_t>(std::lround(8192.0f * g_yz * std::cos(p)));
    s.AccelerometerZ = static_cast<int16_t>(std::lround(-8192.0f * g_yz * std::sin(p)));
    // Right-hand rule: steering RIGHT (+dps) produces negative rate on both
    // flat Z (offset 19 -> AngularVelocityY) and upright Y (offset 17 -> AngularVelocityZ).
    s.AngularVelocityZ = static_cast<int16_t>(std::lround(-steer_rate_dps * std::sin(p) * kLsbPerDegPerSec));
    s.AngularVelocityY = static_cast<int16_t>(std::lround(-steer_rate_dps * std::cos(p) * kLsbPerDegPerSec));
    s.SensorTimestamp = ts;
    return s;
}

void assert_near(float actual, float expected, float tol, const char* label) {
    if (std::fabs(actual - expected) > tol) {
        std::fprintf(stderr, "FAIL [%s]: actual=%.3f expected=%.3f tol=%.3f\n",
                     label, static_cast<double>(actual), static_cast<double>(expected),
                     static_cast<double>(tol));
        std::abort();
    }
}

void assert_near_u8(uint8_t actual, int expected, int tol, const char* label) {
    if (std::abs(static_cast<int>(actual) - expected) > tol) {
        std::fprintf(stderr, "FAIL [%s]: actual=%u expected=%d tol=%d\n",
                     label, actual, expected, tol);
        std::abort();
    }
}

} // namespace

int main() {
    uint32_t ts = 100000;

    // 1. Upright straight -> 0 deg, LX = 128.
    {
        TiltSteeringFilter f;
        f.update(make_upright(0.0f, 90.0f, ts));
        assert_near(f.angle_deg(), 0.0f, 0.1f, "upright_zero_deg");
        assert_near_u8(f.left_stick_x(), 128, 0, "upright_zero_lx");
    }

    // 2. Upright 45 deg right and left, held steady for 2 seconds (no snap-back!).
    {
        TiltSteeringFilter f;
        f.update(make_upright(45.0f, 90.0f, ts));
        for (int i = 0; i < 500; ++i) {
            ts += kTicksPer4Ms;
            f.update(make_upright(45.0f, 90.0f, ts, 0.0f));
        }
        assert_near(f.angle_deg(), 45.0f, 0.5f, "upright_hold_right_45_deg");
        assert_near_u8(f.left_stick_x(), 191, 2, "upright_hold_right_45_lx");

        f.reset();
        f.update(make_upright(-45.0f, 90.0f, ts));
        for (int i = 0; i < 500; ++i) {
            ts += kTicksPer4Ms;
            f.update(make_upright(-45.0f, 90.0f, ts, 0.0f));
        }
        assert_near(f.angle_deg(), -45.0f, 0.5f, "upright_hold_left_45_deg");
        assert_near_u8(f.left_stick_x(), 65, 2, "upright_hold_left_45_lx");
    }

    // 3. Full lock +-90 deg.
    {
        TiltSteeringFilter f;
        f.update(make_upright(90.0f, 90.0f, ts));
        assert_near_u8(f.left_stick_x(), 255, 0, "upright_full_right");
        f.reset();
        f.update(make_upright(-90.0f, 90.0f, ts));
        assert_near_u8(f.left_stick_x(), 0, 0, "upright_full_left");
    }

    // 4. Over-90-deg lock latch: twisting to 115 deg right stays pinned at 255,
    //    then unwinds smoothly when returning back to 45 deg.
    {
        TiltSteeringFilter f;
        f.update(make_upright(0.0f, 90.0f, ts));
        const int steps = 60; // 240 ms turn to 115 deg (~479 deg/s)
        const float rate = 115.0f / (steps * 0.004f);
        for (int i = 1; i <= steps; ++i) {
            ts += kTicksPer4Ms;
            const float deg = (115.0f * i) / steps;
            f.update(make_upright(deg, 90.0f, ts, rate));
        }
        assert_near_u8(f.left_stick_x(), 255, 0, "over_90_stays_pinned");
        assert_near(f.angle_deg(), 90.0f, 1.0f, "over_90_angle_pinned");

        // Now turn back to 45 deg and hold for 0.8s.
        for (int i = 0; i < 200; ++i) {
            ts += kTicksPer4Ms;
            f.update(make_upright(45.0f, 90.0f, ts, 0.0f));
        }
        assert_near(f.angle_deg(), 45.0f, 1.0f, "over_90_unwinds_cleanly");
    }

    // 5. Fast turn-in via gyro works identically at flat (0), tilted (45), upright (90).
    for (float pitch : {0.0f, 45.0f, 90.0f}) {
        TiltSteeringFilter f;
        f.update(make_upright(0.0f, pitch, ts));
        // Rotate 0 -> 40 deg in 100 ms (400 deg/s).
        for (int i = 1; i <= 25; ++i) {
            ts += kTicksPer4Ms;
            f.update(make_upright(40.0f * i / 25.0f, pitch, ts, 400.0f));
        }
        assert_near(f.angle_deg(), 40.0f, 1.5f, "fast_gyro_track_all_pitches");
    }

    // 6. Deadzone +-1.0 deg -> strictly 128.
    {
        TiltSteeringFilter f;
        f.update(make_upright(1.0f, 90.0f, ts));
        assert_near_u8(f.left_stick_x(), 128, 0, "deadzone_plus_1");
        f.reset();
        f.update(make_upright(-1.0f, 90.0f, ts));
        assert_near_u8(f.left_stick_x(), 128, 0, "deadzone_minus_1");
    }

    // 7. Kerb shock / vibration spike rejected while stationary at 0 deg.
    {
        TiltSteeringFilter f;
        f.update(make_upright(0.0f, 90.0f, ts));
        for (int i = 0; i < 12; ++i) {
            ts += kTicksPer4Ms;
            USBGetStateData shock{};
            shock.AccelerometerX = 16000; // ~2g sideways spike!
            shock.AccelerometerY = 0;
            shock.AccelerometerZ = -8192;
            shock.SensorTimestamp = ts;
            f.update(shock);
        }
        assert(std::fabs(f.angle_deg()) < 4.0f);
    }

    // 8. Complete replacement of physical LeftStickX, other fields untouched.
    {
        tilt_steering_reset();
        USBGetStateData in = make_upright(0.0f, 90.0f, ts);
        in.LeftStickX = 0;
        in.LeftStickY = 200;
        in.TriggerLeft = 180;
        in.TriggerRight = 250;
        tilt_steering_tick(in);
        tilt_steering_filter_report(in);
        assert_near_u8(in.LeftStickX, 128, 0, "replace_lx_zero_to_center");
        assert_near_u8(in.LeftStickY, 200, 0, "preserve_ly");
        assert_near_u8(in.TriggerLeft, 180, 0, "preserve_l2");
        assert_near_u8(in.TriggerRight, 250, 0, "preserve_r2");
    }

    // 9. Free-fall ignored safely (no NaN, holds prior state).
    {
        TiltSteeringFilter f;
        f.update(make_upright(30.0f, 90.0f, ts));
        const uint8_t prev = f.left_stick_x();
        USBGetStateData ff{};
        ff.SensorTimestamp = ts + kTicksPer4Ms;
        f.update(ff);
        assert(!std::isnan(f.angle_deg()));
        assert_near_u8(f.left_stick_x(), prev, 0, "freefall_keeps_state");
    }

    // 10. 32-bit SensorTimestamp wraparound + gamma + invert.
    {
        TiltSteeringConfig cfg;
        cfg.invert = true;
        cfg.gamma = 2.0f;
        TiltSteeringFilter f(cfg);
        f.update(make_upright(45.75f, 90.0f, 0xFFFFF000u));
        f.update(make_upright(45.75f, 90.0f, 0x00001EE0u, 0.0f));
        // Inverted + quadratic curve: ~0.5^2 = 0.25 to the left -> ~128 - 32 = 96.
        assert_near_u8(f.left_stick_x(), 96, 3, "wrap_invert_gamma");
    }

    // 11. Toggle OFF passes physical LeftStickX through untouched; toggle ON
    //     resets state cleanly and resumes steering override.
    {
        tilt_steering_reset();
        if (!tilt_steering_is_enabled()) tilt_steering_toggle();
        assert(tilt_steering_is_enabled());

        USBGetStateData s = make_upright(45.0f, 90.0f, ts);
        s.LeftStickX = 42;
        tilt_steering_tick(s);
        tilt_steering_filter_report(s);
        assert_near_u8(s.LeftStickX, 191, 2, "toggle_on_overrides_lx");

        const bool after_off = tilt_steering_toggle();
        assert(!after_off && !tilt_steering_is_enabled());

        USBGetStateData normal = make_upright(45.0f, 90.0f, ts + kTicksPer4Ms);
        normal.LeftStickX = 42;
        tilt_steering_tick(normal);
        tilt_steering_filter_report(normal);
        assert_near_u8(normal.LeftStickX, 42, 0, "toggle_off_passthrough_left");

        normal.LeftStickX = 213;
        tilt_steering_filter_report(normal);
        assert_near_u8(normal.LeftStickX, 213, 0, "toggle_off_passthrough_right");

        const bool after_on = tilt_steering_toggle();
        assert(after_on && tilt_steering_is_enabled());

        USBGetStateData back_on = make_upright(0.0f, 90.0f, ts + 2 * kTicksPer4Ms);
        back_on.LeftStickX = 42;
        tilt_steering_tick(back_on);
        tilt_steering_filter_report(back_on);
        assert_near_u8(back_on.LeftStickX, 128, 0, "toggle_back_on_resets_and_overrides");
    }

    std::printf("PASS: all 11 tilt_steering test groups passed.\n");
    return 0;
}
