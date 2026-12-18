/*
 * SPDX-License-Identifier: Apache-2.0
 * Motor Driver for Kosmos Proxi Hexapod (PWM Version)
 *
 * The Proxi is a hexapod robot with two motors:
 * 1. Walk motor: Forward (P13) / Backward (P14)
 * 2. Turn motor: Left (P15) / Right (P16)
 *
 * Each motor is controlled via H-Bridge with PWM for speed control.
 * PWM duty cycle controls speed, direction by which pin is active.
 */

#include "motor_driver.h"
#include "robot_state.h"
#include "yaw_controller.h"
#include "sensors.h"

#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/drivers/pwm.h>
#include <zephyr/sys/printk.h>

/* Thread configuration */
#define MOTOR_STACK_SIZE 768
#define MOTOR_PRIORITY 2

K_THREAD_STACK_DEFINE(motor_stack, MOTOR_STACK_SIZE);
static struct k_thread motor_thread_data;
static k_tid_t motor_thread_id;

/*
 * PWM Motor Configuration via Device Tree
 */
#define WALK_FWD_NODE  DT_ALIAS(walk_fwd)
#define WALK_BWD_NODE  DT_ALIAS(walk_bwd)
#define TURN_LEFT_NODE DT_ALIAS(turn_left)
#define TURN_RIGHT_NODE DT_ALIAS(turn_right)

#if DT_NODE_EXISTS(WALK_FWD_NODE)
static const struct pwm_dt_spec walk_fwd = PWM_DT_SPEC_GET(WALK_FWD_NODE);
#else
static const struct pwm_dt_spec walk_fwd = {0};
#endif

#if DT_NODE_EXISTS(WALK_BWD_NODE)
static const struct pwm_dt_spec walk_bwd = PWM_DT_SPEC_GET(WALK_BWD_NODE);
#else
static const struct pwm_dt_spec walk_bwd = {0};
#endif

#if DT_NODE_EXISTS(TURN_LEFT_NODE)
static const struct pwm_dt_spec turn_left = PWM_DT_SPEC_GET(TURN_LEFT_NODE);
#else
static const struct pwm_dt_spec turn_left = {0};
#endif

#if DT_NODE_EXISTS(TURN_RIGHT_NODE)
static const struct pwm_dt_spec turn_right = PWM_DT_SPEC_GET(TURN_RIGHT_NODE);
#else
static const struct pwm_dt_spec turn_right = {0};
#endif

/* Motor state */
static volatile bool motors_enabled = false;
static bool driver_ready;
static atomic_t pwm_pair;
static K_MUTEX_DEFINE(output_lock);
static uint32_t generation, last_command;
#define MOTOR_WATCHDOG_MS 750U

/* Current motor command (for telemetry) */
static volatile int8_t current_cmd_linear = 0;
static volatile int8_t current_cmd_angular = 0;

/* PWM period (1kHz = 1000us) */
#define PWM_PERIOD_NS 1000000

/* Minimum PWM to overcome motor deadzone (%) */
#define MIN_DUTY_PERCENT 20

/* Threshold for activation (avoid jitter from controller) */
#define ACTIVATION_THRESHOLD 15

/* ============================================================================
 * Internal Functions
 * ============================================================================ */

static inline int16_t motor_clamp(int16_t val, int16_t min, int16_t max)
{
    if (val < min) return min;
    if (val > max) return max;
    return val;
}

/**
 * Convert percent (-100 to 100) to PWM pulse width
 * Applies minimum duty cycle scaling
 */
static uint32_t percent_to_pulse(int16_t percent)
{
    if (percent <= 0) {
        return 0;
    }

    /* Scale 1-100 to MIN_DUTY_PERCENT-100 range */
    uint32_t scaled = MIN_DUTY_PERCENT +
                      ((uint32_t)percent * (100 - MIN_DUTY_PERCENT)) / 100;

    return (PWM_PERIOD_NS * scaled) / 100;
}

/**
 * Set walk motor speed and direction
 * direction: positive = forward, negative = backward, 0 = stop
 */
static void set_walk_motor(int16_t direction)
{
    if (!device_is_ready(walk_fwd.dev) || !device_is_ready(walk_bwd.dev)) {
        return;
    }

    direction = motor_clamp(direction, -100, 100);

    if (direction > ACTIVATION_THRESHOLD) {
        /* Forward */
        uint32_t pulse = percent_to_pulse(direction);
        pwm_set_dt(&walk_bwd, PWM_PERIOD_NS, 0);
        pwm_set_dt(&walk_fwd, PWM_PERIOD_NS, pulse);
    } else if (direction < -ACTIVATION_THRESHOLD) {
        /* Backward */
        uint32_t pulse = percent_to_pulse(-direction);
        pwm_set_dt(&walk_fwd, PWM_PERIOD_NS, 0);
        pwm_set_dt(&walk_bwd, PWM_PERIOD_NS, pulse);
    } else {
        /* Stop */
        pwm_set_dt(&walk_fwd, PWM_PERIOD_NS, 0);
        pwm_set_dt(&walk_bwd, PWM_PERIOD_NS, 0);
    }
}

/**
 * Set turn motor speed and direction
 * direction: positive = right, negative = left, 0 = stop
 */
static void set_turn_motor(int16_t direction)
{
    if (!device_is_ready(turn_left.dev) || !device_is_ready(turn_right.dev)) {
        return;
    }

    direction = motor_clamp(direction, -100, 100);

    if (direction > ACTIVATION_THRESHOLD) {
        /* Turn right */
        uint32_t pulse = percent_to_pulse(direction);
        pwm_set_dt(&turn_left, PWM_PERIOD_NS, 0);
        pwm_set_dt(&turn_right, PWM_PERIOD_NS, pulse);
    } else if (direction < -ACTIVATION_THRESHOLD) {
        /* Turn left */
        uint32_t pulse = percent_to_pulse(-direction);
        pwm_set_dt(&turn_right, PWM_PERIOD_NS, 0);
        pwm_set_dt(&turn_left, PWM_PERIOD_NS, pulse);
    } else {
        /* Stop */
        pwm_set_dt(&turn_left, PWM_PERIOD_NS, 0);
        pwm_set_dt(&turn_right, PWM_PERIOD_NS, 0);
    }
}

static int8_t signed_duty(int16_t cmd)
{
    cmd = motor_clamp(cmd,-100,100);
    if (cmd >= -ACTIVATION_THRESHOLD && cmd <= ACTIVATION_THRESHOLD) return 0;
    int percent = percent_to_pulse(cmd < 0 ? -cmd : cmd) / (PWM_PERIOD_NS / 100);
    return cmd < 0 ? -percent : percent;
}

void motor_get_duty(int8_t *walk, int8_t *turn)
{
    uint32_t pair = motors_enabled ? (uint32_t)atomic_get(&pwm_pair) : 0;
    *walk = (int8_t)pair;
    *turn = (int8_t)(pair >> 8);
}

static void stop_all_motors(void)
{
    atomic_clear(&pwm_pair);
    if (device_is_ready(walk_fwd.dev)) {
        pwm_set_dt(&walk_fwd, PWM_PERIOD_NS, 0);
    }
    if (device_is_ready(walk_bwd.dev)) {
        pwm_set_dt(&walk_bwd, PWM_PERIOD_NS, 0);
    }
    if (device_is_ready(turn_left.dev)) {
        pwm_set_dt(&turn_left, PWM_PERIOD_NS, 0);
    }
    if (device_is_ready(turn_right.dev)) {
        pwm_set_dt(&turn_right, PWM_PERIOD_NS, 0);
    }
}

/* ============================================================================
 * Motor Driver Thread
 * ============================================================================ */

static void motor_thread_fn(void *p1, void *p2, void *p3)
{
    ARG_UNUSED(p1);
    ARG_UNUSED(p2);
    ARG_UNUSED(p3);

    struct motor_cmd cmd;
    int16_t current_linear = 0;
    int16_t current_angular = 0;
    uint32_t seen = 0;
    int ret;

    while (1) {
        /* Note: Thread is suspended during OTA via k_thread_suspend() */

        /* Check for new motor command */
        ret = k_msgq_get(&motor_cmd_q, &cmd, K_MSEC(20));

        k_mutex_lock(&output_lock, K_FOREVER);
        if (seen != generation) {
            current_linear = current_angular = 0;
            seen = generation;
        }
        if (ret == 0 && cmd.generation == generation) {
            last_command = k_uptime_get_32();
            if (cmd.emergency_stop) {
                current_linear = 0;
                current_angular = 0;
                current_cmd_linear = 0;
                current_cmd_angular = 0;
                stop_all_motors();
                yaw_controller_reset();
                printk("EMERGENCY STOP\n");
            } else {
                current_linear = cmd.linear;
                current_angular = cmd.angular;
                /* Note: telemetry values updated below with actual motor output */
            }
        }

        /* Stop on stale motion commands, including a stalled navigation thread. */
        if (motors_enabled && k_uptime_get_32() - last_command > MOTOR_WATCHDOG_MS &&
            (current_linear || current_angular || yaw_controller_get_target() != 0.0f)) {
            current_linear = current_angular = 0;
            yaw_controller_reset();
            printk("Motor: stale command\n");
        }

        /* Update motors if enabled */
        if (motors_enabled) {
            int16_t angular_output;

            /* Use yaw rate controller if enabled */
            if (yaw_controller_is_enabled()) {
                /* Get current yaw rate from IMU */
                float measured_rate = sensors_get_yaw_rate();

                /* Update controller and get motor output */
                angular_output = yaw_controller_update(measured_rate);

            } else {
                /* Direct pass-through */
                angular_output = current_angular;
            }

            set_walk_motor(current_linear);
            set_turn_motor(angular_output);
            atomic_set(&pwm_pair, (uint8_t)signed_duty(current_linear) |
                        ((uint32_t)(uint8_t)signed_duty(angular_output) << 8));

            /* Update telemetry with ACTUAL output (not input command) */
            current_cmd_linear = (int8_t)current_linear;
            current_cmd_angular = (int8_t)angular_output;

            /* Feed motor command to Kalman filter for prediction */
            sensors_set_motor_cmd((float)angular_output);
        } else {
            current_linear = current_angular = 0;
            current_cmd_linear = current_cmd_angular = 0;
            stop_all_motors();
            sensors_set_motor_cmd(0.0f);
        }
        k_mutex_unlock(&output_lock);
    }
}

/* ============================================================================
 * Public API
 * ============================================================================ */

int motor_driver_init(void)
{
    bool walk_ok = device_is_ready(walk_fwd.dev) && device_is_ready(walk_bwd.dev);
    bool turn_ok = device_is_ready(turn_left.dev) && device_is_ready(turn_right.dev);

    if (!walk_ok) {
        printk("Motor: Walk PWM not ready\n");
    }
    if (!turn_ok) {
        printk("Motor: Turn PWM not ready\n");
    }

    /* Ensure all motors are stopped */
    stop_all_motors();

    driver_ready = walk_ok && turn_ok;
    return driver_ready ? 0 : -ENODEV;
}

void motor_driver_start_thread(void)
{
    motor_thread_id = k_thread_create(&motor_thread_data, motor_stack,
                                      K_THREAD_STACK_SIZEOF(motor_stack),
                                      motor_thread_fn, NULL, NULL, NULL,
                                      MOTOR_PRIORITY, 0, K_NO_WAIT);
    k_thread_name_set(motor_thread_id, "motor");
}

k_tid_t motor_get_thread_id(void)
{
    return motor_thread_id;
}

void motor_set_speeds(int16_t left_percent, int16_t right_percent)
{
    struct motor_cmd cmd = {
        .linear = (left_percent + right_percent) / 2,
        .angular = (right_percent - left_percent) / 2,
        .emergency_stop = false,
    };
    if (motor_submit(&cmd)) motor_emergency_stop();
}

void motor_set_velocity(int16_t linear, int16_t angular)
{
    struct motor_cmd cmd = {
        .linear = motor_clamp(linear, -100, 100),
        .angular = motor_clamp(angular, -100, 100),
        .emergency_stop = false,
    };
    if (motor_submit(&cmd)) motor_emergency_stop();
}

int motor_submit(struct motor_cmd *cmd)
{
    k_mutex_lock(&output_lock, K_FOREVER);
    cmd->generation = generation;
    int err = motors_enabled ? k_msgq_put(&motor_cmd_q, cmd, K_NO_WAIT) : -EACCES;
    k_mutex_unlock(&output_lock);
    return err;
}

/* HID keyboards can send only the press and release. Keep the current
 * command alive without queuing a copy that could race a stop. A delayed
 * refresh cannot revive a stopped motor or extend a different generation. */
void motor_keepalive(uint32_t command_generation)
{
    k_mutex_lock(&output_lock, K_FOREVER);
    uint32_t now = k_uptime_get_32();
    if (motors_enabled && command_generation == generation &&
        now - last_command <= MOTOR_WATCHDOG_MS)
        last_command = now;
    k_mutex_unlock(&output_lock);
}

/* Stop even if the worker has been suspended or just dequeued a command. */
static void halt_locked(void)
{
    /* Reserve zero for inactive holders, even at counter wrap. */
    if (++generation == 0)
        ++generation;
    k_msgq_purge(&motor_cmd_q);
    stop_all_motors();
    current_cmd_linear = current_cmd_angular = 0;
    yaw_controller_reset();
    sensors_set_motor_cmd(0.0f);
}

void motor_emergency_stop(void)
{
    k_mutex_lock(&output_lock, K_FOREVER);
    halt_locked();
    k_mutex_unlock(&output_lock);
}

bool motor_is_active(void)
{
    return motors_enabled;
}

void motor_enable(bool enable)
{
    k_mutex_lock(&output_lock, K_FOREVER);
    motors_enabled = enable && driver_ready && robot_get_state() != ROBOT_STATE_OTA;
    if (!motors_enabled) halt_locked();
    k_mutex_unlock(&output_lock);
}

void motor_get_current_cmd(int8_t *linear, int8_t *angular)
{
    if (linear) {
        *linear = current_cmd_linear;
    }
    if (angular) {
        *angular = current_cmd_angular;
    }
}
