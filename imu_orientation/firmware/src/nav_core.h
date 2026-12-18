/* SPDX-License-Identifier: Apache-2.0 */
#ifndef NAV_CORE_H
#define NAV_CORE_H
#include "autonomous_nav.h"
#include <stdint.h>

#define NAV_SECTORS 18
#define NAV_STEP_DEG 20
#define NAV_SAMPLES 4
#define NAV_MAP_MS 75000U
#define NAV_FRESH_MS 250U
#define NAV_NO_SECTOR 255
#define NAV_SCAN_LIMIT_MS 90000U
#define NAV_SETTLE_LIMIT_MS 3500U
#define NAV_PROBE_MS 450U
#define NAV_LEG_MS 2500U
#define NAV_STALL_MS 2500U

enum nav_reason {
    NAV_NONE,
    NAV_START,
    NAV_NEAR,
    NAV_SEARCH,
    NAV_EXTENDED,
    NAV_GAP,
    NAV_REQUEST,
    NAV_VERIFIED,
    NAV_CRUISE,
    NAV_RECHECK,
    NAV_RETRY,
    NAV_NO_GAP,
    NAV_IR_LOST,
    NAV_MAG_LOST,
    NAV_STALLED,
    NAV_TURN_TIMEOUT,
    NAV_SCAN_TIMEOUT,
    NAV_UNSTABLE,
    NAV_REPEATED,
    NAV_TOO_CLOSE,
    NAV_COURSE,
    NAV_DRIVER,
    NAV_SURVEY,
    NAV_COMPLETE,
    NAV_MANUAL,
    NAV_STOP
};

struct nav_input {
    uint32_t now, ir_ms, imu_ms;
    float heading, magnetic, yaw, gravity;
    uint16_t left, right, fast_left, fast_right;
    bool ir_ok, imu_ok, stopped, at_ir_limit;
};
struct nav_sector {
    uint32_t timestamp;
    uint16_t mm;
    bool unstable;
};
/* A bumper release permanently removes permission to walk after the turn. */
enum bumper_mode { BUMPER_NONE, BUMPER_HELD, BUMPER_TURN_ONLY };
struct nav_core {
    enum bumper_mode bumper;
    enum autonav_state state;
    enum nav_reason reason;
    struct nav_sector map[NAV_SECTORS];
    uint32_t entered, scan_start, turn_start, last_progress, last_boost, last_ir, last_imu;
    uint32_t motion_start, retired_ms, caution_time, failure_time[2], pause_start;
    float origin, preferred, target, previous, previous_mag;
    float turn_goal, accumulated, measured, best_progress;
    float avoid[2], sample_heading;
    uint16_t near_mm, far_mm, previous_mm, generation;
    int16_t linear;
    float yaw_target;
    uint8_t samples, cursor, chosen, gap_start, gap_size, retries, failures, avoid_count;
    int8_t sign;
    uint8_t pending_pairs;
    enum nav_reason pause_reason;
    bool survey, expanded, historical, scanning, caution;
};

/* Fixed-size pair for the existing BLE channel. Same timestamp for both. */
struct __attribute__((packed)) radar_map {
    uint8_t tag, version;
    uint32_t ms;
    uint16_t heading, origin, target;
    uint8_t state, reason, flags, chosen, left, right;
    uint8_t cells[NAV_SECTORS]; /* cm, bit 6 unreliable, bit 7 recent failure */
};
struct __attribute__((packed)) radar_detail {
    uint8_t tag, version;
    uint32_t ms;
    uint16_t preferred, generation;
    int16_t remaining, yaw;
    uint8_t cursor, gap_start, gap_size, samples;
    uint8_t age[NAV_SECTORS]; /* seconds, 255 unknown */
};
_Static_assert(sizeof(struct radar_map) == 36 && sizeof(struct radar_detail) == 36, "radar frames");

float nav_delta(float to, float from);
void nav_start(struct nav_core *n, const struct nav_input *in, bool survey);
void nav_stop(struct nav_core *n, enum nav_reason reason);
void nav_block(struct nav_core *n, enum nav_reason reason);
void nav_update(struct nav_core *n, const struct nav_input *in, float rate_limit);
void nav_bumper_start(struct nav_core *n, const struct nav_input *in, bool left);
bool nav_relative(struct nav_core *n, const struct nav_input *in, int degrees);
bool nav_pick_gap(struct nav_core *n, uint32_t now);
void nav_radar(const struct nav_core *n, const struct nav_input *in, struct radar_map *map,
               struct radar_detail *detail);
#endif
