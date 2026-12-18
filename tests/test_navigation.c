/* SPDX-License-Identifier: Apache-2.0 */
/* Replay motion and time through the production state machine, including both
 * coordinate conventions, stale data and atlas expiry. */
#include "nav_core.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

static struct nav_input input;
static struct nav_core nav;
static float wrap(float x) { return fmodf(x + 360, 360); }
static void start(float heading, int l, int r, bool survey)
{
    input = (struct nav_input){.now = 500,
                               .ir_ms = 500,
                               .imu_ms = 500,
                               .heading = heading,
                               .magnetic = heading,
                               .left = l,
                               .right = r,
                               .fast_left = l,
                               .fast_right = r,
                               .ir_ok = true,
                               .imu_ok = true,
                               .gravity = 1,
                               .stopped = true};
    nav_start(&nav, &input, survey);
    assert(nav.state == AUTONAV_CHECKING && !nav.linear);
}
static void tick(float angle, int l, int r)
{
    input.now += 50;
    input.ir_ms = input.imu_ms = input.now;
    input.heading = wrap(input.heading + angle);
    input.magnetic = input.heading;
    input.left = input.fast_left = l;
    input.right = input.fast_right = r;
    input.stopped = angle == 0;
    input.yaw = -20 * angle;
    nav_update(&nav, &input, 12);
    if (nav.state != AUTONAV_PROBING && nav.state != AUTONAV_HEADING_HOLD)
        assert(!nav.linear);
    if (nav.state == AUTONAV_BLOCKED || nav.state == AUTONAV_SURVEYED)
        assert(!nav.yaw_target);
    assert(nav.linear >= 0 && nav.linear <= (nav.bumper ? 75 : AUTONAV_SPEED_LINEAR));
}
static void repeat(unsigned n, int mm)
{
    while (n--)
        tick(0, mm, mm);
}
static int count(void)
{
    int c = 0;
    for (int j = 0; j < NAV_SECTORS; j++)
        if (nav.map[j].mm)
            c++;
    return c;
}

static void gap_tests(void)
{
    nav_stop(&nav, NAV_NONE);
    nav.origin = 350;
    nav.preferred = 350;
    nav.map[1] = (struct nav_sector){100, 550, false};
    assert(!nav_pick_gap(&nav, 100));
    nav.map[0] = nav.map[17] = (struct nav_sector){100, 410, false};
    assert(nav_pick_gap(&nav, 100) && nav.chosen == 0 && nav.gap_size == 3);
    nav.map[17].unstable = true;
    assert(!nav_pick_gap(&nav, 100));
    nav.map[17].unstable = false;
    nav.avoid_count = 1;
    nav.avoid[0] = 355;
    nav.failure_time[0] = 100;
    assert(!nav_pick_gap(&nav, 101));
    nav.avoid_count = 0;
    assert(!nav_pick_gap(&nav, 100 + NAV_MAP_MS));
    for (int j = 0; j < 18; j++)
        nav.map[j] = (struct nav_sector){100, 450, false};
    assert(nav_pick_gap(&nav, 100) && nav.gap_size == 18 && nav.chosen == 0);
    nav.historical = true;
    assert(!nav_pick_gap(&nav, 101));
}

static void valid_starts(void)
{
    start(10, 520, 520, false);
    for (int j = 0; j < 35; j++) {
        input.now += 50;
        input.imu_ms = input.now;
        input.ir_ms = input.now - 200;
        if (j >= 10)
            input.ir_ms = 850;
        nav_update(&nav, &input, 12);
        assert(!nav.linear);
        if (nav.state == AUTONAV_BLOCKED)
            break;
    }
    assert(nav.state == AUTONAV_BLOCKED);
    start(0, 500, 500, false);
    input.now = input.imu_ms = input.ir_ms = 900;
    nav_update(&nav, &input, 12);
    for (int k = 1; k <= 3; k++) {
        input.now += 50;
        nav_update(&nav, &input, 12);
        assert(nav.samples == 1 && !nav.linear);
    }
    repeat(3, 500);
    assert(nav.state == AUTONAV_PROBING && !nav.linear);
    repeat(1, 500);
    assert(nav.linear == AUTONAV_PROBE_LINEAR);
    repeat(12, 510);
    assert(nav.state == AUTONAV_HEADING_HOLD);
    tick(0, 385, 510);
    assert(nav.linear == AUTONAV_PROBE_LINEAR);
    repeat(9, 385);
    assert(nav.linear > AUTONAV_PROBE_LINEAR && nav.linear < AUTONAV_SPEED_LINEAR);
    input.fast_right = 190; /* instant stop before filter catches up */
    nav_update(&nav, &input, 12);
    assert(nav.state == AUTONAV_CHECKING && !nav.linear && !nav.yaw_target);
    start(5, 500, 500, false);
    repeat(60, 500);
    assert(nav.state == AUTONAV_CHECKING && !nav.linear);
}

static void faults(void)
{
    start(10, 480, 480, false);
    repeat(25, 480);
    input.imu_ok = false;
    nav_update(&nav, &input, 12);
    assert(nav.reason == NAV_MAG_LOST && !nav.linear);
    input.imu_ok = true;
    repeat(130, 480);
    assert(nav.state == AUTONAV_BLOCKED);
    start(10, 520, 520, false);
    repeat(25, 520);
    input.ir_ok = false;
    nav_update(&nav, &input, 12);
    assert(nav.reason == NAV_IR_LOST && !nav.linear);
    start(10, 500, 500, false);
    input.gravity = 1.5f;
    repeat(72, 500);
    assert(nav.reason == NAV_UNSTABLE);
    start(10, 100, 550, false);
    tick(0, 100, 550);
    assert(nav.reason == NAV_TOO_CLOSE);
    start(10, 200, 170, false);
    repeat(65, 180);
    assert(nav.reason == NAV_STALLED);
    start(10, 500, 500, false);
    input.heading = NAN;
    nav_update(&nav, &input, 12);
    assert(nav.reason == NAV_MAG_LOST);
    start(10, 500, 500, false);
    nav_update(&nav, &input, NAN);
    assert(nav.reason == NAV_DRIVER);
    start(10, 550, 550, false);
    repeat(26, 550);
    assert(nav.linear == 45);
    start(10, 500, 500, false);
    repeat(26, 500);
    input.heading = 40;
    nav_update(&nav, &input, 12);
    assert(nav.reason == NAV_COURSE && !nav.linear);
    start(10, 500, 500, false);
    repeat(25, 500);
    assert(nav_relative(&nav, &input, 180));
    input.now += AUTONAV_TURNING_TIMEOUT;
    tick(0, 500, 500);
    assert(nav.reason == NAV_TURN_TIMEOUT && !nav.linear);
    start(0, 500, 500, false);
    repeat(25, 500);
    nav_relative(&nav, &input, 90);
    for (int j = 0; j < 51; j++) {
        input.imu_ms = input.ir_ms = input.now += 50;
        input.heading += .5f; /* command-predicted motion without compass progress */
        nav_update(&nav, &input, 12);
    }
    assert(nav.reason == NAV_STALLED);
    start(0, 200, 170, false);
    repeat(12, 190);
    input.now += NAV_SCAN_LIMIT_MS;
    tick(0, 190, 190);
    assert(nav.reason == NAV_SCAN_TIMEOUT);
    nav_stop(&nav, NAV_MANUAL);
    assert(nav.state == AUTONAV_DISABLED && !nav.linear && !nav.yaw_target);
}

static void half_turn(void)
{
    start(348, 500, 500, false);
    repeat(25, 500);
    assert(nav_relative(&nav, &input, 180));
    assert(!nav.linear);
    for (int k = 0; k < 88; k++)
        tick(2.f, 500, 500);
    assert(nav.state == AUTONAV_TURNING);
    tick(5, 500, 500); /* 176° to 181° crosses the former unreachable exact threshold */
    assert(nav.state == AUTONAV_VERIFYING);

    repeat(12, 500);
    assert(nav.state == AUTONAV_PROBING && nav.linear == AUTONAV_PROBE_LINEAR);
}

static void scenario(int side, int gap, bool survey, bool obstruct)
{
    start(358, 200, 200, survey);
    int visits[18] = {0}, last = -1;
    for (int k = 0; k < 2200; k++) {
        if (nav.state == AUTONAV_CHECKING) {
            tick(0, side > 0 ? 235 : 175, side < 0 ? 235 : 175);
        } else {
            int idx = nav.cursor;
            if (idx < 18 && idx != last) {
                ++visits[idx];
                last = idx;
            }
            int value = 185;
            if (gap && ((idx + 18 - gap) % 18 <= 1 || idx == gap - 1))
                value = 465;
            if (idx == (side > 0 ? 1 : 17) && gap && gap != 2 && gap != 16)
                value = 550;
            if (nav.state == AUTONAV_VERIFYING || nav.state == AUTONAV_TURNING)
                value = obstruct ? 200 : 470;
            tick(-nav.yaw_target * .05f, value, value);
        }
        if (nav.state == AUTONAV_BLOCKED || nav.state == AUTONAV_SURVEYED ||
            nav.state == AUTONAV_PROBING || nav.reason == NAV_RETRY)
            break;
    }
    if (survey) {
        assert(nav.state == AUTONAV_SURVEYED && count() == 18);
        assert(fabsf(nav_delta(input.heading, 358)) < 6);
        repeat(30, 500);
        assert(!nav.linear && nav.state == AUTONAV_SURVEYED);
    } else if (!gap) {
        assert(count() == 18 && nav.reason == NAV_NO_GAP);
        for (int j = 1; j < 18; j++)
            assert(visits[j] == 1);
    } else if (obstruct) {
        assert(nav.reason == NAV_RETRY && nav.failures == 1 && !nav.linear);
    } else {
        assert(nav.state == AUTONAV_PROBING && nav.chosen == gap && nav.gap_size == 3);
        assert(count() == ((gap == 2 || gap == 16) ? 7 : 18));
        assert(visits[1] == 1 && visits[17] == 1);
        assert(fabsf(nav_delta(input.heading, wrap(358 + gap * 20))) < 6);
        struct radar_map m;
        struct radar_detail det;
        repeat(190, 480);
        nav_radar(&nav, &input, &m, &det);
        assert(m.chosen == gap && (m.cells[gap] & 63));
        repeat(20, 480);
        nav_radar(&nav, &input, &m, &det);
        assert(m.chosen == NAV_NO_SECTOR && !det.gap_size);
        for (int j = 0; j < NAV_SECTORS; j++)
            assert(!(m.cells[j] & 63));
    }
}
static void memory_and_time(void)
{
    start(350, 480, 480, false);
    input.now = input.imu_ms = input.ir_ms = UINT32_MAX - 310;
    nav_start(&nav, &input, false);
    repeat(14, 480);
    assert(nav.state == AUTONAV_PROBING && nav.linear > 0);
    for (int j = 0; j < 3; j++) {
        /* Set up independent failed probesteps without resetting the history. */
        input.heading = wrap(350 + j * 60);
        nav.target = input.heading;
        nav.motion_start = input.now;
        nav.state = AUTONAV_PROBING;
        tick(0, 200, 500);
        assert(!nav.linear && !nav.yaw_target);
    }
    assert(nav.reason == NAV_REPEATED && nav.state == AUTONAV_BLOCKED);
    repeat(40, 550);
    assert(!nav.linear && nav.state == AUTONAV_BLOCKED);
    nav_start(&nav, &input, false);
    repeat(14, 500);
    assert(nav.linear > 0 && !nav.failures);
    start(10, 520, 520, false);
    repeat(23, 520);
    nav_relative(&nav, &input, -90);
    for (int k = 0; k < 45; k++)
        tick(-2, 520, 520);
    assert(nav.state == AUTONAV_VERIFYING);
    repeat(10, 180);
    assert(nav.state == AUTONAV_CHECKING && nav.reason == NAV_RETRY && !nav.linear);
    start(10, 520, 520, false);
    repeat(23, 520);
    /* A growing obstacle on just the left may not be masked by a long
     * averaged distance. */
    input.fast_left = 249;
    nav_update(&nav, &input, 12);
    assert(!nav.linear && nav.state == AUTONAV_CHECKING);
}

static void verify_limits(void)
{
    start(0, 500, 500, false);
    input.ir_ok = false;
    nav_start(&nav, &input, false);
    assert(nav.reason == NAV_IR_LOST && !nav.linear);
    input.ir_ok = true;
    input.imu_ok = false;
    nav_start(&nav, &input, false);
    assert(nav.reason == NAV_MAG_LOST && !nav.linear);
    assert(!nav_relative(&nav, &input, 90));
    start(0, 500, 500, false);
    repeat(25, 500);
    assert(!nav_relative(&nav, &input, 23));
    assert(nav_relative(&nav, &input, 90));
    tick(31, 500, 500);
    assert(nav.reason == NAV_MAG_LOST && !nav.linear);
    start(0, 500, 500, false);
    repeat(7, 500);
    assert(nav.samples == 2);
    input.heading = input.magnetic = 4;
    repeat(1, 500);
    assert(!nav.samples && !nav.linear);
    /* A post-turn overshoot permits two bounded corrections. */
    start(0, 500, 500, false);
    repeat(25, 500);
    assert(nav_relative(&nav, &input, 90));
    for (int i = 0; i < 6; i++)
        tick(15, 500, 500);
    for (int j = 0; j < 3; j++) {
        assert(nav.state == AUTONAV_VERIFYING);
        input.heading = input.magnetic = j % 2 ? 82 : 98;
        repeat(6, 500);
        if (j < 2) {
            assert(nav.state == AUTONAV_TURNING && !nav.linear);
            tick(j % 2 ? 8 : -8, 500, 500);
        }
    }
    assert(nav.reason == NAV_UNSTABLE && nav.state == AUTONAV_BLOCKED);
    start(0, 500, 500, false);
    repeat(25, 500);
    nav_relative(&nav, &input, 90);
    for (int i = 0; i < 6; i++)
        tick(15, 500, 500);
    input.now = input.imu_ms = input.ir_ms = input.now + 400;
    input.heading = 94;
    input.magnetic = 101;
    input.stopped = true;
    input.yaw = 0;
    nav_update(&nav, &input, 12);
    assert(!nav.samples && !nav.linear);
    nav.chosen = 4;
    for (int j = 3; j <= 5; j++)
        nav.map[j] = (struct nav_sector){input.now, 480, false};
    nav.map[3].timestamp -= NAV_MAP_MS;
    input.heading = 90;
    repeat(4, 500);
    assert(nav.reason == NAV_RETRY && !nav.linear);
}

static void bumper_rate_profile(void)
{
    for (int dir = -1; dir <= 1; dir += 2) {
        start(355, 500, 500, false);
        input.now = input.ir_ms = input.imu_ms = UINT32_MAX - 700;
        nav_bumper_start(&nav, &input, dir > 0);
        repeat(2, 500);
        assert(!nav.yaw_target);
        tick(0, 500, 500);
        assert(nav.yaw_target == -dir * 36);
        for (int j = 0; j < 8; j++)
            tick(dir * 10, 500, 500);
        assert(nav.yaw_target == -dir * 13.5f);
        repeat(6, 500);
        assert(nav.yaw_target == -dir * 13.5f);
        repeat(2, 500); /* 350 and 400 ms since the last 3° of progress */
        assert(nav.yaw_target == -dir * 31);
        repeat(3, 500);
        assert(nav.yaw_target == -dir * 13.5f);
        tick(0, 500, 500);
        assert(nav.yaw_target == -dir * 31);
        repeat(22, 500);
        assert(nav.state == AUTONAV_BLOCKED && nav.reason == NAV_STALLED);
        assert(!nav.linear && !nav.yaw_target);

        start(0, 500, 500, false);
        nav_bumper_start(&nav, &input, dir > 0);
        repeat(3, 500);
        for (int j = 0; j < 42; j++)
            tick(dir * 2, 500, 500);
        /* At 40°/s the motor needs to stop before the remaining 6°. */
        assert(nav.state == AUTONAV_VERIFYING && !nav.yaw_target);
    }
    start(0, 500, 500, false);
    nav.state = AUTONAV_HEADING_HOLD;
    assert(nav_relative(&nav, &input, 90));
    repeat(8, 500);
    assert(nav.yaw_target == -12); /* Original navigation profile */
}

static void bumper_dropout(void)
{
    for (int fault = 0; fault < 2; fault++) {
        start(0, 500, 500, false);
        nav_bumper_start(&nav, &input, true);
        repeat(5, 500);
        assert(nav.yaw_target < 0);
        input.imu_ok = !fault;
        input.ir_ok = fault;
        tick(1, 500, 500);
        assert(!nav.linear && !nav.yaw_target && nav.pending_pairs == 2);
        input.imu_ok = input.ir_ok = true;
        nav_update(&nav, &input, 12); /* Duplicate timestamps cannot rearm. */
        assert(nav.pending_pairs == 2 && !nav.yaw_target);
        tick(1, 500, 500);
        assert(nav.pending_pairs == 1 && !nav.yaw_target);
        tick(1, 500, 500);
        assert(!nav.pending_pairs && nav.yaw_target < 0);
        input.imu_ok = !fault;
        input.ir_ok = fault;
        tick(0, 500, 500);
        input.imu_ok = input.ir_ok = true;
        input.now += 150;
        tick(0, 500, 500);
        assert(nav.state == AUTONAV_BLOCKED);
        assert(nav.reason == (fault ? NAV_MAG_LOST : NAV_IR_LOST));
        assert(!nav.linear && !nav.yaw_target);
    }
    start(0, 500, 500, false);
    nav_bumper_start(&nav, &input, true);
    repeat(5, 500);
    input.ir_ok = false;
    tick(0, 500, 500);
    input.ir_ok = true;
    tick(0, 500, 250);
    assert(nav.reason == NAV_TOO_CLOSE && nav.state == AUTONAV_BLOCKED);

    start(0, 500, 500, false);
    nav_bumper_start(&nav, &input, true);
    repeat(5, 500);
    input.ir_ms -= 251;
    nav_update(&nav, &input, 12);
    assert(nav.reason == NAV_IR_LOST && nav.state == AUTONAV_BLOCKED);
}

static void bumper_clearance(void)
{
    /* Neither phase may fall into the autonomous search/retry pipeline. */
    const int distances[] = {270, 271, 290, 399, 400};
    for (unsigned k = 0; k < sizeof(distances) / sizeof(*distances); k++) {
        int mm = distances[k];
        start(320, 500, 500, false);
        nav_bumper_start(&nav, &input, true);
        repeat(3, 500);
        for (int j = 0; j < 6; j++)
            tick(15, mm, 500);
        assert(nav.state == AUTONAV_VERIFYING && !nav.linear);
        repeat(12, mm);
        if (mm <= 270) {
            assert(nav.state == AUTONAV_BLOCKED && !nav.linear);
            repeat(50, 500);
            assert(nav.state == AUTONAV_BLOCKED && !nav.linear);
        } else {
            assert(nav.state == AUTONAV_HEADING_HOLD && nav.linear == (mm < 400 ? 60 : 75));
            input.fast_right = 399;
            nav_update(&nav, &input, 12);
            assert(nav.linear == 60);
            repeat(3, 500);
            nav_update(&nav, &input, 12);
            assert(nav.linear == 60);
            tick(0, 500, 500);
            assert(nav.linear == 75);
            input.fast_right = 270;
            nav_update(&nav, &input, 12);
            assert(nav.state == AUTONAV_BLOCKED && !nav.linear && !nav.yaw_target);
        }
    }
    start(10, 500, 500, false);
    input.imu_ok = false;
    nav_bumper_start(&nav, &input, false);
    assert(nav.state == AUTONAV_BLOCKED && nav.reason == NAV_MAG_LOST);
    start(10, 500, 500, false);
    input.stopped = false;
    nav_bumper_start(&nav, &input, true);
    assert(nav.state == AUTONAV_BLOCKED && nav.reason == NAV_DRIVER);
}

int main(void)
{
    bumper_dropout();
    bumper_rate_profile();
    bumper_clearance();
    verify_limits();
    gap_tests();
    valid_starts();
    faults();
    half_turn();
    memory_and_time();
    for (int side = -1; side <= 1; side += 2) {
        scenario(side, 0, false, false);
        scenario(side, 2, false, false);
        scenario(side, 16, false, false);
        scenario(side, 9, false, false);
        scenario(side, 2, false, true);
        scenario(side, 0, true, false);
    }
    puts("PASS: navigation, both sweep orders, 180° crossing, 360° survey, gap choice, brake, "
         "confirmation and fault stops");
}
