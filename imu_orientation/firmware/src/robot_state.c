/*
 * SPDX-License-Identifier: Apache-2.0
 * Robot State and Inter-Thread Communication
 */

#include "robot_state.h"
#include <zephyr/kernel.h>

/* ============================================================================
 * Message Queue Definitions
 * ============================================================================ */

/* Controller → Kinematic: Motor commands (4 items, align 4) */
K_MSGQ_DEFINE(motor_cmd_q, sizeof(struct motor_cmd), 4, 4);

/* Any → Display: Display state changes (2 items, align 4) */
K_MSGQ_DEFINE(display_state_q, sizeof(enum display_state), 2, 4);

/* Sensors → Kinematic: Obstacle detection (4 items, align 4) */
K_MSGQ_DEFINE(obstacle_q, sizeof(struct obstacle_info), 4, 4);

/* Any → Audio: Sound events (8 items, align 4) */
K_MSGQ_DEFINE(sound_q, sizeof(enum sound_event), 8, 4);

/* ============================================================================
 * Global State
 * ============================================================================ */

static enum robot_state current_state = ROBOT_STATE_IDLE;
static K_MUTEX_DEFINE(state_mutex);

enum robot_state robot_get_state(void)
{
    enum robot_state state;
    k_mutex_lock(&state_mutex, K_FOREVER);
    state = current_state;
    k_mutex_unlock(&state_mutex);
    return state;
}

void robot_set_state(enum robot_state state)
{
    k_mutex_lock(&state_mutex, K_FOREVER);
    /* Late HID and navigation callbacks cannot leave update mode. */
    if (current_state != ROBOT_STATE_OTA)
        current_state = state;
    k_mutex_unlock(&state_mutex);
}

void robot_end_update(bool connected)
{
    k_mutex_lock(&state_mutex, K_FOREVER);
    if (current_state == ROBOT_STATE_OTA)
        current_state = connected ? ROBOT_STATE_CONNECTED : ROBOT_STATE_IDLE;
    k_mutex_unlock(&state_mutex);
}

bool robot_is_controller_connected(void)
{
    enum robot_state state = robot_get_state();
    return state == ROBOT_STATE_CONNECTED || state == ROBOT_STATE_AUTONOMOUS;
}
