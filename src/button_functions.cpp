//
// BOOTSEL button gestures, split out of bt.cpp.
//

#include "port/port.h"
#include "button_functions.h"

#include <cstdio>

#include "bt.h"
#include "config.h"
#include "tilt_steering.h"
#if ENABLE_BATT_LED
#include "battery_led.h"
#endif

// Gesture timing (ms). Using elapsed timestamps keeps behavior accurate even
// when polling cadence changes or an audio encode delays a main-loop pass.
static constexpr uint32_t HOLD_MS = 1500;          // ~1.5 s held -> clear all pairings
static constexpr uint32_t CLICK_WINDOW_MS = 500;   // ~500 ms allowed between clicks
#if defined(PORT_PLATFORM_BL616)
static constexpr uint32_t POLL_MS = 10;            // 100 Hz on BL616 (GPIO read only)
static constexpr int DEBOUNCE_SAMPLES = 2;         // 20 ms stable edge
#else
static constexpr uint32_t POLL_MS = 100;           // Keep 10 Hz cadence on RP2350/ESP32
static constexpr int DEBOUNCE_SAMPLES = 1;
#endif

// FSM: 0 idle, 1 pressing (counting for hold), 2 held (fired), 3 wait-for-next-click.
static int button_fsm = 0;
static uint32_t button_press_start_ms = 0;
static uint32_t button_wait_start_ms = 0;
static int button_click_count = 0;
static uint32_t button_last_check_ms = 0;
static uint32_t blacklist_last_check_ms = 0;
static bool button_stable_pressed = false;
static bool button_candidate_pressed = false;
static int button_candidate_count = 0;

static void toggle_tilt_steering_with_led() {
    // Steady LED reflects active mode while connected: ON = tilt ON,
    // OFF = normal gamepad mode. Hold off low-battery blink briefly so the
    // new state is immediately readable even at <=10% battery.
    const bool enabled = tilt_steering_toggle();
#if ENABLE_BATT_LED
    battery_led_suppress(3000);
#endif
    if (bt_is_connected()) {
        port::led_set(enabled && !get_config().disable_pico_led);
    }
    printf("[BTN] BOOT short press - tilt steering %s\n", enabled ? "ON" : "OFF");
}

// Act on a completed click sequence once the inter-click window closes.
static void button_dispatch(int clicks) {
    if (clicks <= 1) {
        bt_bootsel_click_action(); // single click -> pair / switch controller
    } else if (clicks == 2) {
        // double click -> normal reboot.
        printf("[BTN] BOOTSEL double click - reboot\n");
        port::reboot(); // noreturn
    } else if (port::has_bootloader_reboot()) {
        // triple click -> reboot into the ROM bootloader for reflashing.
        printf("[BTN] BOOTSEL triple click - reboot to BOOTSEL\n");
        port::reboot_to_bootloader(); // noreturn
    } else {
        toggle_tilt_steering_with_led();
    }
}

// Poll BOOTSEL and dispatch gestures:
//   - On BL616 Haute 4DS (no software bootloader reboot) while connected:
//       short press (on release, < 1.5 s) -> toggle tilt steering immediately
//       (no click window, no accidental disconnect/reboot)
//       hold (>= 1.5 s)                   -> clear all pairings
//   - While disconnected (or on other targets):
//       1 click -> pair/search, 2 clicks -> reboot, hold (>= 1.5 s) -> clear all pairings
// Also services the deferred blacklist persist on its 100 ms cadence.
void button_check() {
    // No connection gate: safe to poll during audio because port::boot_button_pressed()
    // uses flash_safe_execute(), which parks core1 (the audio core) for the QSPI
    // CSn float -- see flash_safe_execute_core_init() and PICO_FLASH_ASSUME_CORE1_SAFE=0.
    const uint32_t now = port::now_ms();
    if (now - blacklist_last_check_ms >= 100) {
        blacklist_last_check_ms = now;
        bt_blacklist_persist_if_dirty();
    }
    if (now - button_last_check_ms < POLL_MS) return;
    button_last_check_ms = now;

    const bool raw_pressed = port::boot_button_pressed();
    if (raw_pressed == button_candidate_pressed) {
        if (button_candidate_count < DEBOUNCE_SAMPLES) {
            button_candidate_count++;
        }
    } else {
        button_candidate_pressed = raw_pressed;
        button_candidate_count = 1;
    }
    if (button_candidate_count >= DEBOUNCE_SAMPLES) {
        button_stable_pressed = button_candidate_pressed;
    }
    const bool pressed = button_stable_pressed;
    const bool connected_toggle_mode = !port::has_bootloader_reboot() && bt_is_connected();

    switch (button_fsm) {
        case 0: // IDLE - wait for the first press
            if (pressed) {
                button_fsm = 1;
                button_press_start_ms = now;
            }
            break;
        case 1: // PRESSING - wait for hold threshold or release
            if (pressed) {
                if (now - button_press_start_ms >= HOLD_MS) {
                    button_click_count = 0;
                    button_fsm = 2;
                    bt_bootsel_hold_action();
                }
            } else if (connected_toggle_mode) {
                // Fire immediately on release while connected so rapid toggles
                // never fall into click/double-click disconnect or reboot.
                button_click_count = 0;
                button_fsm = 0;
                toggle_tilt_steering_with_led();
            } else {
                // released before the hold threshold -> count this click and
                // wait to see whether more clicks follow
                button_click_count++;
                button_fsm = 3;
                button_wait_start_ms = now;
            }
            break;
        case 2: // HELD - hold already fired, wait for release
            if (!pressed) {
                button_fsm = 0;
            }
            break;
        case 3: // WAIT - released; watch for the next press inside the window
            if (connected_toggle_mode) {
                // Controller finished connecting mid-window; drop stale clicks
                // so a pre-connect press never disconnects it.
                button_click_count = 0;
                button_fsm = 0;
            } else if (pressed) {
                button_fsm = 1;
                button_press_start_ms = now;
            } else if (now - button_wait_start_ms >= CLICK_WINDOW_MS) {
                int clicks = button_click_count;
                button_click_count = 0;
                button_fsm = 0;
                button_dispatch(clicks);
            }
            break;
    }
}
