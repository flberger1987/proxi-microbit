/*
 * SPDX-License-Identifier: Apache-2.0
 * Autonomous Navigation Module
 *
 * Implements autonomous navigation with obstacle avoidance.
 * Uses IR sensors for obstacle detection and IMU for heading tracking.
 */

#include <zephyr/kernel.h>
#include <zephyr/sys/printk.h>
#include <zephyr/settings/settings.h>

#include "autonomous_nav.h"
#include "nav_core.h"
#include "fft_service.h"
#include "mag_service.h"
#include <math.h>
#include <zephyr/bluetooth/services/nus.h>
#include "robot_state.h"
#include "motor_driver.h"
#include "ir_sensors.h"
#include "sensors.h"
#include "audio.h"
#include "ble_central.h"
#include "yaw_controller.h"

/* ============================================================================
 * Thread Configuration
 * ============================================================================ */

#define AUTONAV_THREAD_STACK_SIZE 2048
#define AUTONAV_THREAD_PRIORITY 6
#define AUTONAV_UPDATE_INTERVAL_MS 50 /* 20 Hz update rate */

K_THREAD_STACK_DEFINE(autonav_thread_stack, AUTONAV_THREAD_STACK_SIZE);
static struct k_thread autonav_thread_data;
static k_tid_t autonav_thread_id;

/* ============================================================================
 * State Variables (protected by autonav_mutex)
 * ============================================================================ */

/* Mutex for thread-safe access to autonav state */
static K_MUTEX_DEFINE(autonav_mutex);

static struct nav_core planner;
static atomic_t radar_requested;
static atomic_t radar_since;
/* Heading PI controller state */
static float heading_integral = 0.0f; /* Integral term for heading error */

/* ============================================================================
 * Runtime-adjustable Controller Parameters
 * ============================================================================ */

/* These can be modified via BLE commands and saved to flash */
static float runtime_heading_kp = HEADING_KP;
static float runtime_heading_ki = HEADING_KI;
static float runtime_heading_kd = HEADING_KD;
static float runtime_heading_i_max = HEADING_I_MAX;
static float runtime_heading_d_max = HEADING_D_MAX;
static float runtime_yaw_rate_max = AUTONAV_YAW_RATE_MAX;

/* Previous error for derivative calculation */
static float prev_heading_error = 0.0f;

/* ============================================================================
 * PID Settings Flash Persistence
 * ============================================================================ */

#define PID_SETTINGS_VERSION 2 /* Incremented for KD addition */

struct pid_settings {
    uint8_t version;
    float kp;
    float ki;
    float kd;
    float i_max;
    float d_max;
    float yaw_max;
};

static int pid_settings_set(const char *name, size_t len, settings_read_cb read_cb, void *cb_arg)
{
    if (strcmp(name, "data") == 0) {
        struct pid_settings loaded;
        ssize_t rc = read_cb(cb_arg, &loaded, sizeof(loaded));
        if (rc < 0) {
            return rc;
        }
        if (rc != sizeof(loaded)) {
            return -EINVAL;
        }
        if (!isfinite(loaded.kp) || !isfinite(loaded.ki) || !isfinite(loaded.kd) ||
            !isfinite(loaded.i_max) || !isfinite(loaded.d_max) || !isfinite(loaded.yaw_max) ||
            loaded.kp < 0 || loaded.ki < 0 || loaded.kd < 0 || loaded.i_max < 0 ||
            loaded.d_max < 0 || loaded.yaw_max < 2 || loaded.yaw_max > 100 || loaded.kp > 100 ||
            loaded.ki > 100 || loaded.kd > 100 || loaded.i_max > 100 || loaded.d_max > 100)
            return -EINVAL;
        if (loaded.version != PID_SETTINGS_VERSION) {
            printk("PID: Ignoring old settings version %d\n", loaded.version);
            return 0;
        }
        runtime_heading_kp = loaded.kp;
        runtime_heading_ki = loaded.ki;
        runtime_heading_kd = loaded.kd;
        runtime_heading_i_max = loaded.i_max;
        runtime_heading_d_max = loaded.d_max;
        runtime_yaw_rate_max = loaded.yaw_max;
    }
    return 0;
}

static int pid_settings_export(int (*cb)(const char *name, const void *value, size_t val_len))
{
    struct pid_settings current = {
        .version = PID_SETTINGS_VERSION,
        .kp = runtime_heading_kp,
        .ki = runtime_heading_ki,
        .kd = runtime_heading_kd,
        .i_max = runtime_heading_i_max,
        .d_max = runtime_heading_d_max,
        .yaw_max = runtime_yaw_rate_max,
    };
    return cb("pid/data", &current, sizeof(current));
}

SETTINGS_STATIC_HANDLER_DEFINE(pid, "pid", NULL, pid_settings_set, NULL, pid_settings_export);

static struct nav_input read_input(void)
{
    struct nav_input in = {0};
    sensors_navigation_sample(&in);
    ir_navigation_sample(&in);
    int8_t walk, turn;
    motor_get_duty(&walk, &turn);
    in.stopped = walk == 0 && turn == 0;
    in.now = k_uptime_get_32();
    return in;
}

/* Reset both loops and flush pending drive commands at every stop. */
static void halt(void)
{
    heading_integral = prev_heading_error = 0;
    yaw_controller_set_target(0);
    motor_emergency_stop();
}

static float cruise_rate(float heading)
{
    float err = -nav_delta(planner.target, heading);
    if (fabsf(err) <= HEADING_TOLERANCE) {
        heading_integral *= .9f;
        prev_heading_error = 0;
        return CLAMP(heading_integral, -runtime_yaw_rate_max, runtime_yaw_rate_max);
    }
    float p = err * runtime_heading_kp;
    if (fabsf(p + heading_integral) < runtime_yaw_rate_max)
        heading_integral = CLAMP(heading_integral + err * runtime_heading_ki * .05f,
                                 -runtime_heading_i_max, runtime_heading_i_max);
    float d = CLAMP((err - prev_heading_error) * runtime_heading_kd / .05f, -runtime_heading_d_max,
                    runtime_heading_d_max);
    prev_heading_error = err;
    return CLAMP(p + heading_integral + d, -runtime_yaw_rate_max, runtime_yaw_rate_max);
}

static void autonav_thread_fn(void *p1, void *p2, void *p3)
{
    ARG_UNUSED(p1);
    ARG_UNUSED(p2);
    ARG_UNUSED(p3);
    while (true) {
        k_msleep(AUTONAV_UPDATE_INTERVAL_MS);
        if (robot_get_state() == ROBOT_STATE_OTA)
            continue;
        k_mutex_lock(&autonav_mutex, K_FOREVER);
        enum autonav_state prior = planner.state;
        if (prior != AUTONAV_DISABLED && prior != AUTONAV_BLOCKED && prior != AUTONAV_SURVEYED) {
            struct nav_input in = read_input();
            if (!motor_is_active() || !yaw_controller_is_enabled() ||
                !robot_is_controller_connected() || (planner.bumper && !ble_central_is_connected()) ||
                fft_busy() || mag_training() ||
                !isfinite(runtime_yaw_rate_max) || runtime_yaw_rate_max < 2) {
                nav_block(&planner, NAV_DRIVER);
            } else {
                nav_update(&planner, &in, runtime_yaw_rate_max);
            }
            if (planner.pending_pairs == 2 ||
                (prior != planner.state && !planner.linear && planner.yaw_target == 0))
                halt();
            float rate = planner.state == AUTONAV_HEADING_HOLD ? cruise_rate(in.heading)
                                                               : planner.yaw_target;
            if (planner.bumper && planner.state == AUTONAV_TURNING)
                yaw_controller_set_quarter_turn(rate);
            else
                yaw_controller_set_target(rate);
            if (planner.linear || rate != 0) {
                struct motor_cmd cmd = {.linear = planner.linear};
                if (motor_submit(&cmd)) {
                    nav_block(&planner, NAV_DRIVER);
                    halt();
                }
            }
            if (planner.state == AUTONAV_BLOCKED)
                audio_play(SOUND_ERROR);
            else if (planner.state == AUTONAV_SURVEYED)
                audio_play(SOUND_CALIBRATION_DONE);
        }
        k_mutex_unlock(&autonav_mutex);
    }
}

int autonav_init(void)
{
    return 0;
}

void autonav_start_thread(void)
{
    autonav_thread_id = k_thread_create(
        &autonav_thread_data, autonav_thread_stack, K_THREAD_STACK_SIZEOF(autonav_thread_stack),
        autonav_thread_fn, NULL, NULL, NULL, AUTONAV_THREAD_PRIORITY, 0, K_NO_WAIT);

    k_thread_name_set(autonav_thread_id, "autonav");
}

k_tid_t autonav_get_thread_id(void) { return autonav_thread_id; }

static void start(bool survey)
{
    k_mutex_lock(&autonav_mutex, K_FOREVER);
    if ((planner.state == AUTONAV_DISABLED || planner.state == AUTONAV_BLOCKED ||
         planner.state == AUTONAV_SURVEYED) &&
        motor_is_active() && robot_is_controller_connected() && !fft_busy() && !mag_training() &&
        !sensors_is_calibrating()) {
        struct nav_input in = read_input();
        halt();
        nav_start(&planner, &in, survey);
        if (planner.state == AUTONAV_BLOCKED)
            audio_play(SOUND_ERROR);
    }
    k_mutex_unlock(&autonav_mutex);
}

/* The HID callback and the 50 ms planner must agree on release versus
 * transition to forward travel. Handle both under the same mutex. */
bool autonav_bumper_input(uint16_t buttons, uint16_t pressed, bool deflected)
{
    const unsigned mask = XBOX_BTN_LB | XBOX_BTN_RB;
    uint16_t bumper = buttons & mask;
    bool conflict = deflected || (buttons & ~mask);
    k_mutex_lock(&autonav_mutex, K_FOREVER);
    bool consume = planner.bumper || bumper;
    if (planner.bumper) {
        if (conflict || pressed || (!bumper && planner.state == AUTONAV_HEADING_HOLD)) {
            nav_stop(&planner, NAV_MANUAL);
            halt();
        } else if (!bumper) {
            planner.bumper = BUMPER_TURN_ONLY;
        }
    } else if (bumper && (pressed & mask)) {
        struct nav_input in = read_input();
        bool available = planner.state == AUTONAV_DISABLED || planner.state == AUTONAV_BLOCKED ||
                         planner.state == AUTONAV_SURVEYED;
        halt();
        nav_stop(&planner, NAV_STOP);
        if (!conflict && available && in.stopped && motor_is_active() &&
            robot_is_controller_connected() && !fft_busy() && !mag_training() &&
            !ir_sensors_is_calibrating())
            nav_bumper_start(&planner, &in, bumper == XBOX_BTN_LB);
    }
    k_mutex_unlock(&autonav_mutex);
    return consume;
}

void autonav_enable(void) { start(false); }
void autonav_survey(void) { start(true); }

static void disable(enum nav_reason reason)
{
    k_mutex_lock(&autonav_mutex, K_FOREVER);
    if (planner.state != AUTONAV_DISABLED) {
        nav_stop(&planner, reason);
        halt();
    }
    k_mutex_unlock(&autonav_mutex);
}

void autonav_disable(void) { disable(NAV_STOP); }
void autonav_manual_override(void) { disable(NAV_MANUAL); }

enum autonav_state autonav_get_state(void)
{
    k_mutex_lock(&autonav_mutex, K_FOREVER);
    enum autonav_state state = planner.state;
    k_mutex_unlock(&autonav_mutex);
    return state;
}

char autonav_stop_symbol(void)
{
    k_mutex_lock(&autonav_mutex, K_FOREVER);
    enum nav_reason r = planner.reason;
    k_mutex_unlock(&autonav_mutex);
    if (r == NAV_IR_LOST)
        return 'I';
    if (r == NAV_MAG_LOST)
        return 'M';
    if (r == NAV_NEAR || r == NAV_TOO_CLOSE)
        return '!';
    return 'X';
}

bool autonav_is_enabled(void) { return autonav_get_state() != AUTONAV_DISABLED; }

void autonav_turn_relative(int16_t degrees)
{
    k_mutex_lock(&autonav_mutex, K_FOREVER);
    struct nav_input in = read_input();
    if (nav_relative(&planner, &in, degrees))
        halt();
    k_mutex_unlock(&autonav_mutex);
}

float autonav_get_target_heading(void)
{
    k_mutex_lock(&autonav_mutex, K_FOREVER);
    float heading = (planner.state == AUTONAV_DISABLED || planner.state == AUTONAV_BLOCKED ||
                     planner.state == AUTONAV_SURVEYED)
                        ? -1
                        : planner.target;
    k_mutex_unlock(&autonav_mutex);
    return heading;
}

/* Read-only diagnostics. Navigation always runs locally even without NUS. */
void autonav_radar_request(void)
{
    atomic_set(&radar_since, (atomic_val_t)k_uptime_get_32());
    atomic_set(&radar_requested, 1);
}

void autonav_radar_stream(void)
{
    static uint32_t last;
    uint32_t now = k_uptime_get_32();
    if (!atomic_get(&radar_requested) || now - (uint32_t)atomic_get(&radar_since) > 3500 ||
        now - last < 100)
        return;
    struct radar_map map;
    struct radar_detail detail;
    k_mutex_lock(&autonav_mutex, K_FOREVER);
    struct nav_input in = read_input();
    nav_radar(&planner, &in, &map, &detail);
    k_mutex_unlock(&autonav_mutex);
    last = now;
    if (!bt_nus_send(NULL, (const uint8_t *)&map, sizeof(map)))
        bt_nus_send(NULL, (const uint8_t *)&detail, sizeof(detail));
}

/* ============================================================================
 * Runtime Parameter API (for BLE tuning)
 * ============================================================================ */

void autonav_set_pid_params(float kp, float ki, float kd, float i_max, float d_max, float yaw_max)
{
    k_mutex_lock(&autonav_mutex, K_FOREVER);

    runtime_heading_kp = kp;
    runtime_heading_ki = ki;
    runtime_heading_kd = kd;
    runtime_heading_i_max = i_max;
    runtime_heading_d_max = d_max;
    runtime_yaw_rate_max = yaw_max;

    /* Reset integral and derivative terms when parameters change */
    heading_integral = 0.0f;
    prev_heading_error = 0.0f;

    k_mutex_unlock(&autonav_mutex);
}

void autonav_get_pid_params(float *kp, float *ki, float *kd, float *i_max, float *d_max,
                            float *yaw_max)
{
    k_mutex_lock(&autonav_mutex, K_FOREVER);

    if (kp)
        *kp = runtime_heading_kp;
    if (ki)
        *ki = runtime_heading_ki;
    if (kd)
        *kd = runtime_heading_kd;
    if (i_max)
        *i_max = runtime_heading_i_max;
    if (d_max)
        *d_max = runtime_heading_d_max;
    if (yaw_max)
        *yaw_max = runtime_yaw_rate_max;

    k_mutex_unlock(&autonav_mutex);
}

int autonav_save_pid_params(void)
{
    struct pid_settings current = {
        .version = PID_SETTINGS_VERSION,
        .kp = runtime_heading_kp,
        .ki = runtime_heading_ki,
        .kd = runtime_heading_kd,
        .i_max = runtime_heading_i_max,
        .d_max = runtime_heading_d_max,
        .yaw_max = runtime_yaw_rate_max,
    };

    int err = settings_save_one("pid/data", &current, sizeof(current));
    if (err) {
        printk("PID: Failed to save to flash (err %d)\n", err);
    }
    return err;
}
