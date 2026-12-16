/* SPDX-License-Identifier: Apache-2.0 */
#ifndef PROXI_DANCE_H
#define PROXI_DANCE_H
#include <stdbool.h>
#include <stdint.h>
struct bt_conn;
#define DANCE_SONGS 3
#define DANCE_BEATS 48
#define DANCE_WALK 16
#define DANCE_EVENT 32
#define FLOOR_EVENT (DANCE_EVENT + DANCE_SONGS * DANCE_BEATS)

/* Shared by firmware and the desktop preview. Negative pulses turn left or walk backward.
 * The 25 LED bits run from bottom row to top, low bit on the right. */
struct dance_beat {
    int8_t pulse; /* 50 ms units, magnitude >=16 selects the walking motor */
    uint8_t icon;
    uint16_t phrase;
};
struct dance_score {
    uint16_t period, count;
    struct dance_beat beat[DANCE_BEATS];
};
extern const struct dance_score dances[DANCE_SONGS];
uint32_t dance_lights(unsigned icon, unsigned half);
/* Shared with the Mac. One entry per 2 s bar, in degrees from the start.
 * 100 is a paired step and 101 is a rest. Neither changes the target. */
#define DANCE_PAIR 100
#define DANCE_REST 101
extern const int8_t dance_floor[52];
float dance_target(void);
bool dance_active(void);
bool dance_input(uint16_t buttons, uint16_t edge, bool moving);
uint32_t dance_tick(void);
void dance_cancel(void);
bool dance_command(struct bt_conn *conn, const char *cmd);
#endif
