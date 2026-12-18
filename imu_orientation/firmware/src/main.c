/*
 * SPDX-License-Identifier: Apache-2.0
 * Kosmos Proxi Robot - Xbox Controller Remote Control
 *
 * micro:bit v2 firmware for controlling the Kosmos Proxi robot
 * via Xbox Wireless Controller over BLE.
 *
 * Features:
 * - BLE Central: Connect to Xbox Wireless Controller
 * - BLE Peripheral: NUS for debugging/IMU data (when enabled)
 * - Differential drive motor control
 * - PWM audio feedback
 * - 5x5 LED display animations
 *
 * Button A: Long press (1s) → Start pairing mode
 * Button B: (Reserved for future use)
 */

#include "dance.h"
#include "bench.h"
#include "fft_service.h"
#include "mag_fft.h"
#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/sys/printk.h>
#include <zephyr/sys/time_units.h>
#include <zephyr/input/input.h>
#include <zephyr/display/mb_display.h>
#include <string.h>

#include "robot_state.h"
#include "version.h"
#include "sensors.h"
#include "mag_service.h"
#include "orientation.h"
#include "serial_output.h"
#include "smp_bt.h"
#include "ble_output.h"
#include "ble_central.h"
#include "ble_keyboard.h"
#include "reset_trace.h"
#include <zephyr/bluetooth/services/nus.h>
#include "hid_parser.h"
#include "motor_driver.h"
#include "audio.h"
#include "motor_test.h"
#include "ir_sensors.h"
#include "autonomous_nav.h"
#include "yaw_controller.h"
#include "telemetry.h"
#include "boot_control.h"
#ifdef PROXI_IR_PROBE
#include "ir_probe.h"
static bool probe_active;
#endif

/* Embedded version string for OTA tool detection */
#ifdef __ELF__
__attribute__((section(".rodata.proxi_release")))
#endif
const struct proxi_release_info proxi_release __attribute__((used)) = {
        .trace_magic = 0x50580000U ^ BUILD_NUMBER,
        .marker = FW_VERSION_MARKER,
};

/* ============================================================================
 * Display Animations
 * ============================================================================ */

/* Pulsing heart animation (~1Hz) - Idle state */
static const struct mb_image heart_animation[] = {
    /* Small heart */
    MB_IMAGE(
        { 0, 0, 0, 0, 0 },
        { 0, 1, 0, 1, 0 },
        { 0, 1, 1, 1, 0 },
        { 0, 0, 1, 0, 0 },
        { 0, 0, 0, 0, 0 }
    ),
    /* Big heart */
    MB_IMAGE(
        { 0, 1, 0, 1, 0 },
        { 1, 1, 1, 1, 1 },
        { 1, 1, 1, 1, 1 },
        { 0, 1, 1, 1, 0 },
        { 0, 0, 1, 0, 0 }
    ),
};

/* Rotating dot animation - Pairing state */
static const struct mb_image pairing_animation[] = {
    MB_IMAGE({ 1, 0, 0, 0, 0 }, { 0, 0, 0, 0, 0 }, { 0, 0, 0, 0, 0 }, { 0, 0, 0, 0, 0 }, { 0, 0, 0, 0, 0 }),
    MB_IMAGE({ 0, 1, 0, 0, 0 }, { 0, 0, 0, 0, 0 }, { 0, 0, 0, 0, 0 }, { 0, 0, 0, 0, 0 }, { 0, 0, 0, 0, 0 }),
    MB_IMAGE({ 0, 0, 1, 0, 0 }, { 0, 0, 0, 0, 0 }, { 0, 0, 0, 0, 0 }, { 0, 0, 0, 0, 0 }, { 0, 0, 0, 0, 0 }),
    MB_IMAGE({ 0, 0, 0, 1, 0 }, { 0, 0, 0, 0, 0 }, { 0, 0, 0, 0, 0 }, { 0, 0, 0, 0, 0 }, { 0, 0, 0, 0, 0 }),
    MB_IMAGE({ 0, 0, 0, 0, 1 }, { 0, 0, 0, 0, 0 }, { 0, 0, 0, 0, 0 }, { 0, 0, 0, 0, 0 }, { 0, 0, 0, 0, 0 }),
    MB_IMAGE({ 0, 0, 0, 0, 0 }, { 0, 0, 0, 0, 1 }, { 0, 0, 0, 0, 0 }, { 0, 0, 0, 0, 0 }, { 0, 0, 0, 0, 0 }),
    MB_IMAGE({ 0, 0, 0, 0, 0 }, { 0, 0, 0, 0, 0 }, { 0, 0, 0, 0, 1 }, { 0, 0, 0, 0, 0 }, { 0, 0, 0, 0, 0 }),
    MB_IMAGE({ 0, 0, 0, 0, 0 }, { 0, 0, 0, 0, 0 }, { 0, 0, 0, 0, 0 }, { 0, 0, 0, 0, 1 }, { 0, 0, 0, 0, 0 }),
    MB_IMAGE({ 0, 0, 0, 0, 0 }, { 0, 0, 0, 0, 0 }, { 0, 0, 0, 0, 0 }, { 0, 0, 0, 0, 0 }, { 0, 0, 0, 0, 1 }),
    MB_IMAGE({ 0, 0, 0, 0, 0 }, { 0, 0, 0, 0, 0 }, { 0, 0, 0, 0, 0 }, { 0, 0, 0, 0, 0 }, { 0, 0, 0, 1, 0 }),
    MB_IMAGE({ 0, 0, 0, 0, 0 }, { 0, 0, 0, 0, 0 }, { 0, 0, 0, 0, 0 }, { 0, 0, 0, 0, 0 }, { 0, 0, 1, 0, 0 }),
    MB_IMAGE({ 0, 0, 0, 0, 0 }, { 0, 0, 0, 0, 0 }, { 0, 0, 0, 0, 0 }, { 0, 0, 0, 0, 0 }, { 0, 1, 0, 0, 0 }),
    MB_IMAGE({ 0, 0, 0, 0, 0 }, { 0, 0, 0, 0, 0 }, { 0, 0, 0, 0, 0 }, { 0, 0, 0, 0, 0 }, { 1, 0, 0, 0, 0 }),
    MB_IMAGE({ 0, 0, 0, 0, 0 }, { 0, 0, 0, 0, 0 }, { 0, 0, 0, 0, 0 }, { 1, 0, 0, 0, 0 }, { 0, 0, 0, 0, 0 }),
    MB_IMAGE({ 0, 0, 0, 0, 0 }, { 0, 0, 0, 0, 0 }, { 1, 0, 0, 0, 0 }, { 0, 0, 0, 0, 0 }, { 0, 0, 0, 0, 0 }),
    MB_IMAGE({ 0, 0, 0, 0, 0 }, { 1, 0, 0, 0, 0 }, { 0, 0, 0, 0, 0 }, { 0, 0, 0, 0, 0 }, { 0, 0, 0, 0, 0 }),
};

/* Eyes animation - Connected state (blinking) - Eyes at outer edges */
static const struct mb_image eyes_animation[] = {
    /* Eyes wide open - at outer edges */
    MB_IMAGE(
        { 1, 0, 0, 0, 1 },
        { 1, 0, 0, 0, 1 },
        { 0, 0, 0, 0, 0 },
        { 0, 0, 0, 0, 0 },
        { 0, 0, 0, 0, 0 }
    ),
    /* Eyes open (held longer) */
    MB_IMAGE(
        { 1, 0, 0, 0, 1 },
        { 1, 0, 0, 0, 1 },
        { 0, 0, 0, 0, 0 },
        { 0, 0, 0, 0, 0 },
        { 0, 0, 0, 0, 0 }
    ),
    /* Eyes open (held longer) */
    MB_IMAGE(
        { 1, 0, 0, 0, 1 },
        { 1, 0, 0, 0, 1 },
        { 0, 0, 0, 0, 0 },
        { 0, 0, 0, 0, 0 },
        { 0, 0, 0, 0, 0 }
    ),
    /* Eyes half closed */
    MB_IMAGE(
        { 0, 0, 0, 0, 0 },
        { 1, 0, 0, 0, 1 },
        { 0, 0, 0, 0, 0 },
        { 0, 0, 0, 0, 0 },
        { 0, 0, 0, 0, 0 }
    ),
    /* Eyes closed (blink) */
    MB_IMAGE(
        { 0, 0, 0, 0, 0 },
        { 0, 0, 0, 0, 0 },
        { 0, 0, 0, 0, 0 },
        { 0, 0, 0, 0, 0 },
        { 0, 0, 0, 0, 0 }
    ),
};

/* Calibration animation - rotating compass needle */
static const struct mb_image calibration_animation[] = {
    /* North */
    MB_IMAGE(
        { 0, 0, 1, 0, 0 },
        { 0, 0, 1, 0, 0 },
        { 0, 0, 1, 0, 0 },
        { 0, 0, 0, 0, 0 },
        { 0, 0, 0, 0, 0 }
    ),
    /* NE */
    MB_IMAGE(
        { 0, 0, 0, 1, 0 },
        { 0, 0, 1, 0, 0 },
        { 0, 1, 0, 0, 0 },
        { 0, 0, 0, 0, 0 },
        { 0, 0, 0, 0, 0 }
    ),
    /* East */
    MB_IMAGE(
        { 0, 0, 0, 0, 0 },
        { 0, 0, 0, 0, 0 },
        { 1, 1, 1, 0, 0 },
        { 0, 0, 0, 0, 0 },
        { 0, 0, 0, 0, 0 }
    ),
    /* SE */
    MB_IMAGE(
        { 0, 0, 0, 0, 0 },
        { 0, 0, 0, 0, 0 },
        { 0, 1, 0, 0, 0 },
        { 0, 0, 1, 0, 0 },
        { 0, 0, 0, 1, 0 }
    ),
    /* South */
    MB_IMAGE(
        { 0, 0, 0, 0, 0 },
        { 0, 0, 0, 0, 0 },
        { 0, 0, 1, 0, 0 },
        { 0, 0, 1, 0, 0 },
        { 0, 0, 1, 0, 0 }
    ),
    /* SW */
    MB_IMAGE(
        { 0, 0, 0, 0, 0 },
        { 0, 0, 0, 0, 0 },
        { 0, 0, 0, 1, 0 },
        { 0, 0, 1, 0, 0 },
        { 0, 1, 0, 0, 0 }
    ),
    /* West */
    MB_IMAGE(
        { 0, 0, 0, 0, 0 },
        { 0, 0, 0, 0, 0 },
        { 0, 0, 1, 1, 1 },
        { 0, 0, 0, 0, 0 },
        { 0, 0, 0, 0, 0 }
    ),
    /* NW */
    MB_IMAGE(
        { 0, 1, 0, 0, 0 },
        { 0, 0, 1, 0, 0 },
        { 0, 0, 0, 1, 0 },
        { 0, 0, 0, 0, 0 },
        { 0, 0, 0, 0, 0 }
    ),
};

/* Error X mark */
static const struct mb_image img_error = MB_IMAGE(
    { 1, 0, 0, 0, 1 },
    { 0, 1, 0, 1, 0 },
    { 0, 0, 1, 0, 0 },
    { 0, 1, 0, 1, 0 },
    { 1, 0, 0, 0, 1 }
);

/* Success checkmark */
static const struct mb_image img_check = MB_IMAGE(
    { 0, 0, 0, 0, 0 },
    { 0, 0, 0, 0, 1 },
    { 0, 0, 0, 1, 0 },
    { 1, 0, 1, 0, 0 },
    { 0, 1, 0, 0, 0 }
);

/* Empty frame for blinking */
static const struct mb_image img_blank = MB_IMAGE(
    { 0, 0, 0, 0, 0 },
    { 0, 0, 0, 0, 0 },
    { 0, 0, 0, 0, 0 },
    { 0, 0, 0, 0, 0 },
    { 0, 0, 0, 0, 0 }
);

/* Face emoji: Smile (Button A) */
static const struct mb_image face_smile = MB_IMAGE(
    { 0, 1, 0, 1, 0 },
    { 0, 1, 0, 1, 0 },
    { 0, 0, 0, 0, 0 },
    { 1, 0, 0, 0, 1 },
    { 0, 1, 1, 1, 0 }
);

/* Face emoji: Wink (Button B) */
static const struct mb_image face_wink = MB_IMAGE(
    { 0, 1, 0, 0, 0 },
    { 0, 1, 0, 1, 1 },
    { 0, 0, 0, 0, 0 },
    { 1, 0, 0, 0, 1 },
    { 0, 1, 1, 1, 0 }
);

/* Face emoji: Surprised (Button X) */
static const struct mb_image face_surprised = MB_IMAGE(
    { 0, 1, 0, 1, 0 },
    { 0, 1, 0, 1, 0 },
    { 0, 0, 0, 0, 0 },
    { 0, 1, 1, 1, 0 },
    { 0, 1, 1, 1, 0 }
);

/* Face emoji: Frown (Button Y) */
static const struct mb_image face_frown = MB_IMAGE(
    { 0, 1, 0, 1, 0 },
    { 0, 1, 0, 1, 0 },
    { 0, 0, 0, 0, 0 },
    { 0, 1, 1, 1, 0 },
    { 1, 0, 0, 0, 1 }
);

/* OTA download icon - arrow pointing down into box */
static const struct mb_image img_ota_start = MB_IMAGE(
    { 0, 0, 1, 0, 0 },
    { 0, 0, 1, 0, 0 },
    { 1, 0, 1, 0, 1 },
    { 0, 1, 1, 1, 0 },
    { 1, 1, 1, 1, 1 }
);

/* Arrow animation for autonomous mode (forward arrow) */
static const struct mb_image arrow_animation[] = {
    /* Frame 1: Small arrow */
    MB_IMAGE(
        { 0, 0, 1, 0, 0 },
        { 0, 1, 1, 1, 0 },
        { 1, 0, 1, 0, 1 },
        { 0, 0, 1, 0, 0 },
        { 0, 0, 1, 0, 0 }
    ),
    /* Frame 2: Large arrow */
    MB_IMAGE(
        { 0, 0, 1, 0, 0 },
        { 0, 0, 1, 0, 0 },
        { 0, 1, 1, 1, 0 },
        { 1, 0, 1, 0, 1 },
        { 0, 0, 1, 0, 0 }
    ),
};

/* ============================================================================
 * Global State
 * ============================================================================ */

static struct mb_display *disp;
static enum robot_state current_display_state = -1;  /* Force first update */

/* Long press detection */
#define LONG_PRESS_MS 1000        /* Button A: 1 second for pairing */
#define LONG_PRESS_CAL_MS 3000    /* Button B: 3 seconds for calibration */
static volatile int64_t button_a_press_time;
static volatile bool button_a_pressed;
static volatile bool long_press_triggered;

/* Button B long press for magnetometer calibration */
static volatile int64_t button_b_press_time;
static volatile bool button_b_pressed;
static volatile bool button_b_long_press_triggered;

/* Temporary emoji display (flashing for button feedback)
 * Note: Accessed from BLE callback (write) and main loop (read).
 * Race condition is benign - worst case is a single frame delay. */
#define EMOJI_DISPLAY_MS    2000  /* Total display time: 2 seconds */
#define EMOJI_FLASH_MS      250   /* Flash interval: 250ms */
static int64_t emoji_start_time;
static const struct mb_image *current_emoji;
static bool emoji_visible;

/* Proximity-based display blinking
 * - >450mm: no blinking (constant display)
 * - 150mm: 20Hz blinking (50ms period)
 * - Linear interpolation in between */
#define PROX_BLINK_FAR_MM    450   /* No blinking above this distance */
#define PROX_BLINK_CLOSE_MM  150   /* Maximum blink rate at this distance */
#define PROX_BLINK_MAX_HZ    20    /* Maximum blink frequency (20Hz = 50ms period) */
static int64_t prox_blink_last_toggle;
static bool prox_blink_display_on = true;

/* ============================================================================
 * Display Update
 * ============================================================================ */

/**
 * Start displaying a flashing emoji overlay.
 * The emoji will flash (250ms on/off) for 2 seconds.
 * Called from BLE callback, display update happens in main loop.
 */
static void start_emoji_flash(const struct mb_image *emoji)
{
    emoji_start_time = k_uptime_get();
    current_emoji = emoji;
    emoji_visible = true;
}

/**
 * Update the flashing emoji display.
 * Returns true if emoji is still active, false if finished.
 */
static bool update_emoji_flash(void)
{
    if (current_emoji == NULL) {
        return false;
    }

    int64_t elapsed = k_uptime_get() - emoji_start_time;

    /* Check if emoji display time is over */
    if (elapsed >= EMOJI_DISPLAY_MS) {
        current_emoji = NULL;
        emoji_visible = false;
        current_display_state = -1;  /* Force display state refresh */
        return false;
    }

    /* Calculate flash phase (250ms intervals) */
    bool should_be_visible = ((elapsed / EMOJI_FLASH_MS) % 2) == 0;

    if (should_be_visible != emoji_visible) {
        emoji_visible = should_be_visible;
        if (emoji_visible) {
            mb_display_image(disp, MB_DISPLAY_MODE_SINGLE, SYS_FOREVER_MS,
                             current_emoji, 1);
        } else {
            mb_display_image(disp, MB_DISPLAY_MODE_SINGLE, SYS_FOREVER_MS,
                             &img_blank, 1);
        }
    }

    return true;
}

/**
 * Update proximity-based display blinking.
 * Blinks the current display based on IR sensor distance.
 * Returns the half-period in ms (0 = no blinking, display stays on).
 */
static uint32_t get_prox_blink_half_period_ms(void)
{
    float left_mm, right_mm;
    ir_sensors_get_distance(&left_mm, &right_mm);

    /* Use minimum distance (closest obstacle) */
    float min_dist = (left_mm < right_mm) ? left_mm : right_mm;

    if (min_dist >= PROX_BLINK_FAR_MM) {
        return 0;  /* No blinking */
    }

    if (min_dist <= PROX_BLINK_CLOSE_MM) {
        /* Maximum blink rate: 20Hz = 50ms period = 25ms half-period */
        return 1000 / (2 * PROX_BLINK_MAX_HZ);
    }

    /* Linear interpolation: 450mm→0Hz, 150mm→20Hz */
    float freq = PROX_BLINK_MAX_HZ *
                 (PROX_BLINK_FAR_MM - min_dist) /
                 (PROX_BLINK_FAR_MM - PROX_BLINK_CLOSE_MM);

    if (freq < 1.0f) {
        return 0;  /* Less than 1Hz, don't blink */
    }

    /* Half-period in ms */
    return (uint32_t)(500.0f / freq);
}

/**
 * Handle proximity-based display blinking.
 * Returns true if display should be shown, false if blanked.
 */
static bool update_prox_blink(void)
{
    uint32_t half_period = get_prox_blink_half_period_ms();

    if (half_period == 0) {
        /* No blinking - ensure display is on */
        if (!prox_blink_display_on) {
            prox_blink_display_on = true;
            current_display_state = -1;  /* Force refresh */
        }
        return true;
    }

    /* Check if it's time to toggle */
    int64_t now = k_uptime_get();
    if (now - prox_blink_last_toggle >= half_period) {
        prox_blink_last_toggle = now;
        prox_blink_display_on = !prox_blink_display_on;

        if (prox_blink_display_on) {
            current_display_state = -1;  /* Force refresh to show animation */
        } else {
            mb_display_image(disp, MB_DISPLAY_MODE_SINGLE, SYS_FOREVER_MS,
                             &img_blank, 1);
        }
    }

    return prox_blink_display_on;
}

static void update_display_for_state(enum robot_state state)
{
    if (state == current_display_state) {
        return;
    }

    current_display_state = state;

    switch (state) {
    case ROBOT_STATE_IDLE:
        mb_display_image(disp, MB_DISPLAY_MODE_DEFAULT | MB_DISPLAY_FLAG_LOOP,
                         500, heart_animation, ARRAY_SIZE(heart_animation));
        break;

    case ROBOT_STATE_PAIRING:
        mb_display_image(disp, MB_DISPLAY_MODE_DEFAULT | MB_DISPLAY_FLAG_LOOP,
                         100, pairing_animation, ARRAY_SIZE(pairing_animation));
        break;

    case ROBOT_STATE_CONNECTED:
        mb_display_image(disp, MB_DISPLAY_MODE_DEFAULT | MB_DISPLAY_FLAG_LOOP,
                         500, eyes_animation, ARRAY_SIZE(eyes_animation));
        break;

    case ROBOT_STATE_AUTONOMOUS:
        mb_display_image(disp, MB_DISPLAY_MODE_DEFAULT | MB_DISPLAY_FLAG_LOOP,
                         300, arrow_animation, ARRAY_SIZE(arrow_animation));
        break;

    case ROBOT_STATE_OTA:
        /* Show download icon initially - progress handled separately */
        mb_display_image(disp, MB_DISPLAY_MODE_SINGLE, SYS_FOREVER_MS,
                         &img_ota_start, 1);
        break;
    }
}

/**
 * Update OTA progress display - 25 LEDs filling left-to-right, bottom-to-top
 * Each LED = 4% progress (25 LEDs × 4% = 100%)
 * First LED is already lit at 0%, last LED lights up at 96%.
 */
void ota_display_progress(uint8_t percent)
{
    if (robot_get_state() != ROBOT_STATE_OTA) return;

    /* 25 LEDs = 4% per LED, first LED at 0% */
    uint8_t filled_leds = (percent / 4) + 1;
    if (filled_leds > 25) filled_leds = 25;

    /* Build progress image - fill from bottom-left to top-right */
    struct mb_image img = {0};
    for (uint8_t led = 0; led < filled_leds; led++) {
        /* Row: bottom (4) to top (0) */
        uint8_t row = 4 - (led / 5);
        /* Column: left (0) to right (4) */
        uint8_t col = led % 5;
        img.row[row] |= (1 << (4 - col));  /* Set LED bit */
    }

    mb_display_image(disp, MB_DISPLAY_MODE_SINGLE, SYS_FOREVER_MS, &img, 1);
}

/**
 * Show OTA success animation
 */
void ota_display_success(void)
{
    mb_display_image(disp, MB_DISPLAY_MODE_SINGLE, 2000, &img_check, 1);
    audio_play(SOUND_CONNECTED);  /* Success melody */
}

/**
 * Show OTA error animation
 */
void ota_display_error(void)
{
    mb_display_image(disp, MB_DISPLAY_MODE_SINGLE, 2000, &img_error, 1);
    audio_play(SOUND_ERROR);
}

/* ============================================================================
 * BLE Central Callbacks
 * ============================================================================ */

/* Motor driver maps the commands to 20 + floor(0.8 * command) percent PWM. */
#define KB_DRIVE_CMD 75  /* 80% duty */
#define KB_FINE_CMD  60  /* 68% duty */
/* Zero when released, otherwise the generation of the accepted key-down. */
static atomic_t kb_motion;
static volatile bool pad_in_use;

bool robot_bench_ready(void)
{
    return !button_a_pressed && !button_b_pressed && !pad_in_use && !atomic_get(&kb_motion) &&
           !kb_block_motion() && !sensors_is_calibrating() && !ir_sensors_is_calibrating();
}

static void on_controller_connected(void)
{
    atomic_set(&kb_motion,0);
    pad_in_use=true;
    audio_play(SOUND_CONNECTED);
    /* Wait for a neutral report before enabling movement. */
    motor_enable(false);
}

/* Previous button state for edge detection */
static uint16_t prev_controller_buttons = 0;
static uint8_t prev_dpad = XBOX_DPAD_NONE;
static void stop_controller_motion(void)
{
    dance_cancel();
    bench_cancel();
    atomic_set(&kb_motion,0);
    motor_enable(false);
    autonav_disable();
    yaw_controller_enable(false);
    motor_emergency_stop();
}

bool robot_begin_update(void)
{
    if (kb_pairing() || fft_busy() || mag_training() || sensors_is_calibrating() ||
        ir_sensors_is_calibrating() ||
        (robot_get_state() == ROBOT_STATE_PAIRING && !ble_waiting_input()))
        return false;
    /* Block new commands before clearing all owners and queued motion. */
    robot_set_state(ROBOT_STATE_OTA);
    stop_controller_motion();
    kb_require_neutral();
    return true;
}

bool robot_calibrate_parked(void)
{
    int8_t walk,turn;
    motor_get_duty(&walk,&turn);
    if(robot_get_state()!=ROBOT_STATE_CONNECTED || autonav_is_enabled() || walk || turn || dance_active() ||
       fft_busy() || mag_training() || sensors_is_calibrating() || kb_pairing())return false;
    stop_controller_motion();
    return sensors_start_calibration();
}

static void on_controller_disconnected(void)
{
    pad_in_use=false;
    if (robot_is_controller_connected()) audio_play(SOUND_DISCONNECTED);
    stop_controller_motion();

    /* Reset D-Pad state for next connection */
    prev_dpad = XBOX_DPAD_NONE;
    prev_controller_buttons = 0;
}

static void on_controller_input(const struct xbox_input *report)
{
    struct xbox_input input = *report;
    struct motor_cmd cmd;
    hid_input_to_motor_cmd(&input, &cmd);

    /* A stop always wins, even on the same frame as a D-pad command. */
    if (cmd.emergency_stop || button_b_pressed || sensors_is_calibrating() || kb_block_motion()) {
        if (motor_is_active()) stop_controller_motion();
        return;
    }
    bool stick_active = hid_apply_deadzone(input.left_stick_x, HID_DEFAULT_DEADZONE) ||
                        hid_apply_deadzone(input.right_stick_x, HID_DEFAULT_DEADZONE) ||
                        hid_apply_deadzone(input.left_stick_y, HID_DEFAULT_DEADZONE) ||
                        hid_apply_deadzone(input.right_stick_y, HID_DEFAULT_DEADZONE);
    bool trigger_active = input.left_trigger > HID_TRIGGER_THRESHOLD ||
                          input.right_trigger > HID_TRIGGER_THRESHOLD;
    bool moving = stick_active || trigger_active || input.dpad != XBOX_DPAD_NONE;
    bool xbox = ble_central_is_xbox();
    pad_in_use = moving || (xbox && (input.buttons & (XBOX_BTN_LB | XBOX_BTN_RB)));
    if (bench_active()) {
        if (pad_in_use || input.buttons)
            stop_controller_motion();
        return;
    }
    if(atomic_get(&kb_motion)){
        if(!pad_in_use)return;
        stop_controller_motion();
        prev_dpad=input.dpad;
        return;
    }
    if (!motor_is_active()) {
        if (!pad_in_use) {
            prev_dpad = input.dpad;
            prev_controller_buttons = input.buttons;
            yaw_controller_enable(true);
            motor_enable(true);
        }
        return;
    }

    /* Detect button press edges (just pressed this frame) */
    uint16_t just_pressed = (input.buttons ^ prev_controller_buttons) & input.buttons;

    /* While the planner owns motion, even a release combined with Menu or
     * Share must reach the bumper handler instead of arming a dance. */
    if (dance_input(input.buttons, just_pressed, moving || autonav_is_enabled()) ||
        (xbox && autonav_bumper_input(input.buttons, just_pressed, moving))) {
        prev_controller_buttons = input.buttons;
        prev_dpad = input.dpad;
        return;
    }

    /* Detect D-pad edges after the initial neutral report. */
    bool dpad_changed = (input.dpad != prev_dpad);
    bool dpad_up_pressed = false;
    bool dpad_down_pressed = false;
    bool dpad_left_pressed = false;
    bool dpad_right_pressed = false;

    if (dpad_changed) {
        /* Only trigger on transition from NONE to a direction */
        if (prev_dpad == XBOX_DPAD_NONE) {
            dpad_up_pressed = (input.dpad == XBOX_DPAD_UP);
            dpad_down_pressed = (input.dpad == XBOX_DPAD_DOWN);
            dpad_left_pressed = (input.dpad == XBOX_DPAD_LEFT);
            dpad_right_pressed = (input.dpad == XBOX_DPAD_RIGHT);
        }
    }

    /* Only neutral, deliberate D-pad edges can arm autonomous movement.
     * Hold View while pressing Up for a turn-only mapping run. */
    if (!stick_active && !trigger_active && !mag_training() && !fft_busy()) {
        if (dpad_up_pressed) {
            if (input.buttons & XBOX_BTN_VIEW) autonav_survey();
            else autonav_enable();
            if (autonav_is_enabled()) robot_set_state(ROBOT_STATE_AUTONOMOUS);
        } else if (dpad_down_pressed) {
            autonav_turn_relative(180);
        } else if (dpad_left_pressed) {
            autonav_turn_relative(+90);
        } else if (dpad_right_pressed) {
            autonav_turn_relative(-90);
        }
    }

    /* Update previous D-Pad state */
    prev_dpad = input.dpad;

    /* ========== Manual Override Detection (AFTER D-Pad!) ========== */
    if (autonav_is_enabled() && (stick_active || trigger_active)) {
        autonav_manual_override();
    }

    /* ========== Face Button Handling ========== */
    /* A button (Cross on PS5) → Robot chirp + Smile face! */
    if (just_pressed & XBOX_BTN_A) {
        audio_play(SOUND_CHIRP);
        start_emoji_flash(&face_smile);
    }

    /* B button (Circle on PS5) → Click sound + Wink face */
    if (just_pressed & XBOX_BTN_B) {
        audio_play(SOUND_BUTTON_PRESS);
        start_emoji_flash(&face_wink);
    }

    /* X button (Square on PS5) → Trill + Surprised face! */
    if (just_pressed & XBOX_BTN_X) {
        audio_play(SOUND_TRILL);
        start_emoji_flash(&face_surprised);
    }

    /* Y button (Triangle on PS5) → Obstacle warning + Frown face */
    if (just_pressed & XBOX_BTN_Y) {
        audio_play(SOUND_OBSTACLE);
        start_emoji_flash(&face_frown);
    }

    /* Update previous button state */
    prev_controller_buttons = input.buttons;

    /* ========== Motor Control ========== */
    /* Skip sending motor commands if in autonomous mode (autonav controls motors) */
    if (autonav_is_enabled()) {
        return;
    }

    /* Keep fractional trigger resolution and never add the two turn inputs. */
    if (trigger_active)
        yaw_controller_set_triggers(input.left_trigger, input.right_trigger);
    else
        yaw_controller_set_target(cmd.angular * (YAW_RATE_MAX / 100.f));

    /* When yaw controller is active, zero out angular from HID parser
     * (yaw controller computes angular in motor thread) */
    if (yaw_controller_is_enabled()) {
        cmd.angular = 0;
    }

    /* A dropped neutral report must not leave the previous velocity active. */
    if (motor_submit(&cmd)) stop_controller_motion();
}

static void keyboard_release(void)
{
    if (!atomic_set(&kb_motion, 0))
        return;
    motor_emergency_stop();
    if (robot_is_controller_connected())
        yaw_controller_enable(true);
    else
        motor_enable(false);
}

static bool keyboard_drive_allowed(void)
{
    enum robot_state state = robot_get_state();
    return (state == ROBOT_STATE_IDLE || state == ROBOT_STATE_CONNECTED) &&
           !pad_in_use && !button_b_pressed && !kb_block_motion() && kb_status() == KB_READY &&
           !sensors_is_calibrating() && !mag_training() && !fft_busy() &&
           !ir_sensors_is_calibrating() && !autonav_is_enabled() && !bench_active() &&
           !dance_active();
}

/* Recheck the live interlocks every 50 ms, independent of OS key repeat. */
static void keyboard_drive_tick(void)
{
    uint32_t token = (uint32_t)atomic_get(&kb_motion);
    if (!token)
        return;
    if (keyboard_drive_allowed())
        motor_keepalive(token);
    else
        keyboard_release();
}

static void on_keyboard_action(int action)
{
    if (action == KB_RELEASE || action == KB_LOST) {
        keyboard_release();
        return;
    }
    if ((bench_active() || dance_active()) && (action & KB_DIRECTIONS)) {
        stop_controller_motion();
        return;
    }
    if (action & KB_DIRECTIONS) {
        if (!keyboard_drive_allowed())
            return;
        int speed = (action & KB_FINE) ? KB_FINE_CMD : KB_DRIVE_CMD;
        struct motor_cmd cmd = {0};
        if (action & KB_FORWARD) cmd.linear = speed;
        if (action & KB_REVERSE) cmd.linear = -speed;
        if (action & KB_LEFT) cmd.angular = -speed;
        if (action & KB_RIGHT) cmd.angular = speed;
        motor_emergency_stop();
        yaw_controller_enable(false);
        motor_enable(true);
        if (motor_submit(&cmd)) {
            stop_controller_motion();
            return;
        }
        atomic_set(&kb_motion, (atomic_val_t)cmd.generation);
        return;
    }
    if (action == KB_STOP)
        stop_controller_motion();
    const char *event = action == KB_STOP ? "KBD:STOP\r\n" :
                        action == KB_RECORD ? "KBD:REC\r\n" : "KBD:VIEW\r\n";
    if (smp_bt_is_connected() && ble_output_is_enabled())
        bt_nus_send(NULL, event, strlen(event));
}
static atomic_t keyboard_request;
static atomic_t pair_request;

bool robot_request_pairing(char device)
{
    return (device == 'K' || device == 'X') && atomic_cas(&pair_request, 0, device);
}

/* Never run Bluetooth discovery or motor shutdown from the GATT callback. */
static __attribute__((noinline)) bool pair_from_dashboard(char device)
{
    int8_t walk, turn;
    motor_get_duty(&walk, &turn);
    if (!robot_bench_ready() || walk || turn || autonav_is_enabled() || dance_active() ||
        fft_busy() || mag_training() || bench_active() || !ble_stationary_tools_allowed())
        return false;
    if (device == 'X') {
        if (robot_get_state() != ROBOT_STATE_IDLE || ble_central_scan_xbox())
            return false;
    } else {
        if (kb_status() == KB_READY || kb_pair())
            return false;
        ble_prioritize_keyboard();
    }
    stop_controller_motion();
    kb_require_neutral();
    audio_play(SOUND_PAIRING_START);
    return true;
}

static uint32_t first_tap;
static bool tap_armed;
static struct ble_central_callbacks central_callbacks = {
    .connected = on_controller_connected,
    .disconnected = on_controller_disconnected,
    .input_received = on_controller_input,
    .invalid_input = stop_controller_motion,
};

/* ============================================================================
 * Button Handling
 * ============================================================================ */

static void handle_long_press_a(void)
{
    enum robot_state state = robot_get_state();

    if (kb_pairing()) { kb_cancel(); return; }
    if (state == ROBOT_STATE_IDLE && !sensors_is_calibrating()) {
        /* Start pairing */
        audio_play(SOUND_PAIRING_START);
        ble_central_start_scan();
    } else if (robot_is_controller_connected()) {
        stop_controller_motion();
        ble_central_disconnect();
    } else if (state == ROBOT_STATE_PAIRING) {
        /* Cancel pairing */
        ble_central_stop_scan();
    }
}

static void button_cb(struct input_event *evt, void *user_data)
{
    ARG_UNUSED(user_data);

#ifdef PROXI_IR_PROBE
    if (probe_active) return;
#endif
    if (evt->sync == 0) {
        return;
    }

    /* Button A handling - long press detection */
    if (evt->code == INPUT_KEY_A) {
        if (evt->value == 1) {
            /* Button pressed */
            button_a_pressed = true;
            dance_cancel();
            bench_cancel();
            button_a_press_time = k_uptime_get();
            long_press_triggered = false;
        } else {
            /* Button released */
            button_a_pressed = false;

            if (!long_press_triggered) {
                uint32_t now=k_uptime_get_32();
                if (tap_armed && now-first_tap<=500 && !button_b_pressed) {
                    atomic_set(&keyboard_request,1);
                    tap_armed=false;
                } else {
                    first_tap=now;
                    tap_armed=!button_b_pressed;
                }
                /* Short press - play click sound */
                audio_play(SOUND_BUTTON_PRESS);
            }
        }
    }

    /* Button B stops motion immediately. Keep holding to calibrate. */
    if (evt->code == INPUT_KEY_B) {
        if (evt->value == 1) {
            /* Button pressed */
            fft_abort(FFT_CANCEL);
            tap_armed=false;
            button_b_pressed = true;
            button_b_press_time = k_uptime_get();
            button_b_long_press_triggered = false;
            if (robot_is_controller_connected() || atomic_get(&kb_motion)) stop_controller_motion();
        } else {
            /* Button released */
            button_b_pressed = false;

            if (!button_b_long_press_triggered) {
                audio_play(SOUND_BUTTON_PRESS);
            }
        }
    }
}

INPUT_CALLBACK_DEFINE(NULL, button_cb, NULL);

/* ============================================================================
 * Calibration State
 * ============================================================================ */

static volatile bool was_calibrating = false;
static int64_t last_calibration_beep_time = 0;
static int calibration_animation_frame = 0;
#define CALIBRATION_BEEP_INTERVAL_MS 5000  /* Beep every 5 seconds */
#define CALIBRATION_ANIM_INTERVAL_MS 500   /* Animation frame every 500ms */

/* ============================================================================
 * Main Function
 * ============================================================================ */

__attribute__((noinline)) int main(void)
{
    reset_trace_start();
    boot_point_record(BOOT_MAIN);
    int ret;

    printk("Proxi / micro:bit V2. B: stop.\n");

    /* Initialize boot control subsystem */
    ret = boot_control_init();
    if (ret != 0) {
        printk("ERROR: Boot control init failed: %d\n", ret);
        /* Continue anyway - not critical for operation */
    }

#ifdef PROXI_IR_PROBE
    if (ir_probe_requested()) {
        probe_active = true;
        ret = ir_probe_run();
        printk("IR probe startup failed (%d)\n", ret);
        return ret;
    }
#endif

    /* Show firmware version and boot slot info */
    printk("Firmware: %s (Slot %c)\n\n",
           FW_VERSION,
           boot_control_get_active_slot() == SLOT_A ? 'A' : 'B');

    /* Get display */
    disp = mb_display_get();
    if (disp == NULL) {
        printk("ERROR: Display not available\n");
        return -ENODEV;
    }

    /* Preserve the warning delay only for an actual fallback. */
    {
        uint8_t fallback = boot_control_get_fallback_reason();
        if (fallback != BOOT_FALLBACK_NONE) {
            const char *reason_str;
            switch (fallback) {
                case BOOT_FALLBACK_CRC_FAIL:
                    reason_str = "CRC verification failed";
                    break;
                case BOOT_FALLBACK_VERSION:
                    reason_str = "Using lower version";
                    break;
                case BOOT_FALLBACK_BOOT_COUNT:
                    reason_str = "Too many boot failures";
                    break;
                default:
                    reason_str = "Unknown";
                    break;
            }
            printk("BOOT FALLBACK: %s\n", reason_str);

            /* Display error X for 2 seconds */
            mb_display_image(disp, MB_DISPLAY_MODE_SINGLE, 2000, &img_error, 1);
            k_msleep(2000);

            /* Play warning tone (will be initialized later, queue it) */
            /* Note: Audio not yet initialized, warning will be visual + serial only */
        }
    }

    /* Initialize sensors (IMU) */
    ret = sensors_init();
    bool imu_ready = ret == 0;
    if (ret != 0) {
        printk("Sensors init: %d\n", ret);
    }

    /* Initialize BLE (both peripheral and central roles) */
    ret = smp_bt_init();
    if (ret != 0) {
        printk("ERROR: BLE init failed (err %d)\n", ret);
        mb_display_image(disp, MB_DISPLAY_MODE_SINGLE, SYS_FOREVER_MS,
                         &img_error, 1);
        return ret;
    }

    /* Initialize BLE output (NUS for debugging) */
    ret = ble_output_init();
    if (ret != 0) {
        printk("BLE output init: %d\n", ret);
    }

    /* Initialize BLE Central (for Xbox controller) */
    kb_init(on_keyboard_action);
    ret = ble_central_init(&central_callbacks);
    if (ret != 0) {
        printk("ERROR: BLE Central init failed (err %d)\n", ret);
        return ret;
    }

    /* Initialize motor driver */
    ret = motor_driver_init();
    if (ret != 0) {
        printk("Motor driver init: %d\n", ret);
    }

    /* Initialize audio */
    ret = audio_init();
    if (ret != 0) {
        printk("Audio init: %d\n", ret);
    }

#ifdef PROXI_MOTOR_TEST
    /* Bench only. This diagnostic can drive motor GPIOs directly. */
    ret = motor_test_init();
    if (ret != 0) {
        printk("Motor test init: %d\n", ret);
    }

#endif

    /* Initialize IR sensors */
    ret = ir_sensors_init();
    bool ir_ready = ret == 0;
    if (ret != 0) {
        printk("IR sensors init: %d\n", ret);
    }

    /* Initialize autonomous navigation */
    ret = autonav_init();
    if (ret != 0) {
        printk("Autonomous nav init: %d\n", ret);
    }

    /* Initialize yaw rate controller */
    ret = yaw_controller_init();
    if (ret != 0) {
        printk("Yaw controller init: %d\n", ret);
    }

    /* Initialize telemetry */
    ret = telemetry_init();
    if (ret != 0) {
        printk("Telemetry init: %d\n", ret);
    }

    /* Start all threads */
    if (imu_ready) sensors_start_thread();
    serial_output_start_thread();
    ble_output_start_thread();
    motor_driver_start_thread();
    audio_start_thread();
#ifdef PROXI_MOTOR_TEST
    motor_test_start_thread();
#endif
    if (ir_ready) ir_sensors_start_thread();
    autonav_start_thread();
    telemetry_start_thread();

    /* Confirm successful boot (resets boot_count for fallback detection) */
    ret = boot_control_confirm_boot();
    if (ret == 0) {
        boot_point_record(BOOT_READY);
    } else {
        printk("WARNING: Boot confirmation failed (err %d)\n", ret);
    }

    /* The display driver scrolls asynchronously. Reserve only the idle
     * screen for the checkmark and short build label, in 50 ms ticks. */
    const unsigned int label_ticks = 5 * (FW_BUILD_DIGITS + 1);
    unsigned int startup_ticks = 6 + label_ticks;
    mb_display_image(disp, MB_DISPLAY_MODE_SINGLE, 300, &img_check, 1);

    /* Play startup sound */
    audio_play(SOUND_STARTUP);

    /* Try to auto-reconnect to bonded controller */
    if (ble_central_has_bonded_controller()) {
        ble_central_start_reconnect();
    }

    /* Main loop - monitor state and handle long press */
    while (1) {
        k_msleep(50);
        if (startup_ticks)
            --startup_ticks;

        int device = atomic_set(&pair_request, 0);
        if (device && smp_bt_is_connected() && ble_output_is_enabled()) {
            bool accepted = pair_from_dashboard(device);
            const char *reply = accepted ? "PAIR:OK\r\n" : "PAIR:BUSY\r\n";
            bt_nus_send(NULL, reply, strlen(reply));
        }

        if(atomic_cas(&keyboard_request,1,0) && robot_get_state()!=ROBOT_STATE_OTA &&
           !sensors_is_calibrating() && !fft_busy() && !mag_training()){
            if(kb_pairing())kb_cancel();
            else if(kb_status()!=KB_READY){
                stop_controller_motion();
                if(!kb_pair()){
                    ble_prioritize_keyboard();
                    audio_play(SOUND_PAIRING_START);
                }
            }
        }
        if(button_b_pressed && kb_pairing())kb_cancel();
        kb_tick();
        bench_tick();
        uint32_t dance_led = dance_tick();
        keyboard_drive_tick();
        /* Holding both from idle is a deliberate gamepad reset. Suppress
         * both single-button actions until both buttons have been released. */
        static bool combo, combo_done;
        if (button_a_pressed && button_b_pressed && !long_press_triggered &&
            !button_b_long_press_triggered && robot_get_state() == ROBOT_STATE_IDLE &&
            !sensors_is_calibrating()) {
            combo = true;
        }
        if (combo) {
            long_press_triggered = button_b_long_press_triggered = true;
            if (!button_a_pressed || !button_b_pressed) {
                combo_done = true;
                if (!button_a_pressed && !button_b_pressed) combo = combo_done = false;
            } else if (!combo_done &&
                       k_uptime_get() - MAX(button_a_press_time, button_b_press_time) >= 5000) {
                combo_done = true;
                int err = ble_central_forget_gamepads();
                audio_play(err ? SOUND_ERROR : SOUND_CALIBRATION_DONE);
                mb_display_image(disp, MB_DISPLAY_MODE_SINGLE, 1000,
                                 err ? &img_error : &img_check, 1);
                k_msleep(1000);
                current_display_state = -1;
            }
        }
        /* Check for long press on Button A (pairing) */
        if (button_a_pressed && !long_press_triggered) {
            int64_t elapsed = k_uptime_get() - button_a_press_time;
            if (elapsed >= LONG_PRESS_MS) {
                long_press_triggered = true;
                handle_long_press_a();
            }
        }

        /* Check for long press on Button B (Magnetometer calibration - 3 seconds) */
        if (button_b_pressed && !button_b_long_press_triggered &&
            robot_get_state() != ROBOT_STATE_OTA) {
            int64_t elapsed = k_uptime_get() - button_b_press_time;
            if (elapsed >= LONG_PRESS_CAL_MS) {
                button_b_long_press_triggered = true;

                /* Toggle magnetometer calibration */
                if (sensors_is_calibrating() || fft_busy()) {
                    /* Already calibrating - can't stop early, just notify */
                    printk("Magnetometer calibration in progress...\n");
                } else {
                    /* Start magnetometer calibration (30 seconds) */
                    audio_play(sensors_start_calibration() ? SOUND_PAIRING_START : SOUND_ERROR);
                }
            }
        }

        /* Sync display state with autonomous navigation */
        if (robot_is_controller_connected()) {
            if (autonav_is_enabled() && robot_get_state() != ROBOT_STATE_AUTONOMOUS) {
                robot_set_state(ROBOT_STATE_AUTONOMOUS);
            } else if (!autonav_is_enabled() && robot_get_state() == ROBOT_STATE_AUTONOMOUS) {
                robot_set_state(ROBOT_STATE_CONNECTED);
            }
        }

        /* Update flashing emoji (if active) or normal display state */
        /* Skip display update during calibration (handled separately) */
        /* Skip display update during OTA (handled by ota_display_progress) */
        enum robot_state state = robot_get_state();
        /* Keep the passkey on the local matrix. Never print it to NUS or UART. */
        static int overlay=-1;
        static uint32_t display_since;
        static char shown;
        int code=kb_display_code();
        int screen=kb_pairing()?(code>=0?code:1000000):ble_waiting_input()?1000001:-1;
        if(screen!=overlay){
            overlay=screen;
            shown=0;
            display_since=k_uptime_get_32();
            current_display_state=-1;
        }
        if(screen>=0 && state!=ROBOT_STATE_OTA){
            char next=screen==1000000?'K':screen==1000001?'H':
                      kb_digit_at((uint32_t)code,k_uptime_get_32()-display_since);
            if(next!=shown){
                mb_display_print(disp,MB_DISPLAY_MODE_SINGLE,SYS_FOREVER_MS,"%c",next);
                shown=next;
            }
            continue;
        }
        static uint32_t last_dance_led;
        if (dance_led && state == ROBOT_STATE_CONNECTED) {
            if (dance_led != last_dance_led) {
                static struct mb_image frame;
                for (int i = 0; i < 5; i++)
                    frame.row[i] = (dance_led >> (20 - 5*i)) & 31;
                mb_display_image(disp, MB_DISPLAY_MODE_SINGLE, SYS_FOREVER_MS, &frame, 1);
                last_dance_led = dance_led;
                current_emoji = NULL;
                current_display_state = -1;
            }
            continue;
        }
        last_dance_led = 0;
        static enum autonav_state last_halt;
        enum autonav_state halt_state=state==ROBOT_STATE_AUTONOMOUS ?
                                      autonav_get_state() : AUTONAV_DISABLED;
        if ((halt_state==AUTONAV_BLOCKED || halt_state==AUTONAV_SURVEYED) && !sensors_is_calibrating()) {
            if (halt_state!=last_halt) {
                if (halt_state == AUTONAV_BLOCKED)
                    mb_display_print(disp, MB_DISPLAY_MODE_SINGLE, SYS_FOREVER_MS, "%c",
                                     autonav_stop_symbol());
                else
                    mb_display_image(disp, MB_DISPLAY_MODE_SINGLE, SYS_FOREVER_MS, &img_check, 1);
                current_display_state=-1;
            }
        } else if (!sensors_is_calibrating() && state != ROBOT_STATE_OTA && !update_emoji_flash()) {
            /* Check proximity-based blinking (only when connected) */
            bool show_display = true;
            if (robot_is_controller_connected()) {
                show_display = update_prox_blink();
            }

            /* Update display based on robot state (only if not blanked by prox blink) */
            if (state != ROBOT_STATE_IDLE)
                startup_ticks = 0;
            if (show_display && !startup_ticks)
                update_display_for_state(state);
            else if (startup_ticks == label_ticks)
                mb_display_print(disp, MB_DISPLAY_MODE_SCROLL, 250, "%s", FW_BUILD_LABEL);
        }

        last_halt=halt_state;

        /* Handle magnetometer calibration */
        bool is_calibrating = sensors_is_calibrating();

        if (is_calibrating) {
            if (!was_calibrating) {
                /* Calibration just started */
                was_calibrating = true;
                audio_set_muted(true);  /* Mute other sounds */
                last_calibration_beep_time = k_uptime_get();
                calibration_animation_frame = 0;

                /* Show first animation frame */
                mb_display_image(disp, MB_DISPLAY_MODE_SINGLE, SYS_FOREVER_MS,
                                 &calibration_animation[0], 1);
            }

            /* Update animation (rotating compass needle) */
            int64_t now = k_uptime_get();
            static int64_t last_anim_time = 0;
            if (now - last_anim_time >= CALIBRATION_ANIM_INTERVAL_MS) {
                last_anim_time = now;
                calibration_animation_frame = (calibration_animation_frame + 1) %
                                              ARRAY_SIZE(calibration_animation);
                mb_display_image(disp, MB_DISPLAY_MODE_SINGLE, SYS_FOREVER_MS,
                                 &calibration_animation[calibration_animation_frame], 1);
            }

            /* Periodic beep during calibration */
            if (now - last_calibration_beep_time >= CALIBRATION_BEEP_INTERVAL_MS) {
                last_calibration_beep_time = now;
                audio_play(SOUND_CALIBRATION_BEEP);
            }
        } else if (was_calibrating) {
            /* Calibration just finished */
            was_calibrating = false;
            audio_set_muted(false);  /* Unmute sounds */

            bool ok = sensors_calibration_succeeded();
            audio_play(ok ? SOUND_CALIBRATION_DONE : SOUND_ERROR);
            mb_display_image(disp, MB_DISPLAY_MODE_SINGLE, 1500,
                             ok ? &img_check : &img_error, 1);
            k_msleep(1500);
            current_display_state = -1;  /* Force display update */
        }
    }

    return 0;
}
