/* SPDX-License-Identifier: Apache-2.0 */
/* Standalone adapter. Link the production planner and wire encoder without Zephyr. */
#include "nav_core.h"
#include <string.h>
static struct nav_core nav;

void radar_reset(void) { memset(&nav, 0, sizeof(nav)); }
float radar_step(uint32_t now, float heading, float compass, float yaw, int l, int r, int quick_l,
                 int quick_r, int valid, int start, uint8_t *wire)
{
    struct nav_input in = {.now = now,
                           .ir_ms = now,
                           .imu_ms = now,
                           .heading = heading,
                           .magnetic = compass,
                           .yaw = yaw,
                           .gravity = 1,
                           .left = l,
                           .right = r,
                           .fast_left = quick_l,
                           .fast_right = quick_r,
                           .ir_ok = valid & 1,
                           .imu_ok = valid & 2,
                           .stopped = yaw < .5f && yaw > -.5f && !nav.linear};
    if (start)
        nav_start(&nav, &in, start == 2);
    nav_update(&nav, &in, 12);
    struct radar_map m;
    struct radar_detail d;
    nav_radar(&nav, &in, &m, &d);
    memcpy(wire, &m, sizeof(m));
    memcpy(wire + sizeof(m), &d, sizeof(d));
    return nav.yaw_target;
}
