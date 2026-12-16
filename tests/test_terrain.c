/* SPDX-License-Identifier: Apache-2.0
 * Randomized regression test of the planner. The oracle reads the underlying
 * terrain, not the planner's own map or its current intended sector. */
#include "nav_core.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>

static uint32_t seed;
static uint32_t random_value(void)
{
    seed ^= seed << 13;
    seed ^= seed >> 17;
    seed ^= seed << 5;
    return seed;
}
static float wrap(float x) { return fmodf(x + 720, 360); }
static int bearing(float x) { return (int)floorf((wrap(x) + 10) / 20) % 18; }
static int trials[4];
static void run(uint32_t key)
{
    seed = key;
    int terrain[18];
    terrain[0] = 170 + random_value() % 55;
    for (int i = 1; i < 18; i++)
        terrain[i] =
            (random_value() % 100 < 52) ? 435 + random_value() % 106 : 155 + random_value() % 210;
    int fault = random_value() % 10;
    bool survey = fault == 1, jam = fault == 2, missing = fault == 3;
    float origin = random_value() % 360, angle = 0, rate = 0;
    float response = .09f + .01f * (random_value() % 28),
          gain = .84f + .01f * (random_value() % 38);
    struct nav_core n = {0};
    struct nav_input in = {
        .now = random_value(), .ir_ok = true, .imu_ok = true, .gravity = 1, .stopped = true};
    bool verified = false;
    for (int i = 0; i < 2300; i++) {
        rate += ((-n.yaw_target * gain) - rate) * response;
        if (jam)
            rate = 0;
        angle += rate * .05f;
        in.now += 50;
        in.imu_ms = in.ir_ms = in.now;
        in.heading = wrap(origin + angle);
        in.magnetic = wrap(in.heading + ((int)(random_value() % 9) - 4) * .1f);
        in.yaw = -rate;
        in.stopped = n.yaw_target == 0;
        in.left = in.fast_left = terrain[bearing(angle + 2)] + (int)(random_value() % 13) - 6;
        in.right = in.fast_right = terrain[bearing(angle - 2)] + (int)(random_value() % 13) - 6;
        if (!i)
            nav_start(&n, &in, survey);
        if (missing && i == 20)
            in.ir_ok = false;
        if (n.state == AUTONAV_VERIFYING)
            verified = true;
        nav_update(&n, &in, 12);
        assert(n.linear >= 0 && n.linear <= AUTONAV_SPEED_LINEAR);
        if (n.state == AUTONAV_BLOCKED) {
            assert(!n.yaw_target && !n.linear);
            if (jam)
                assert(n.reason == NAV_STALLED);
            if (missing)
                assert(n.reason == NAV_IR_LOST);
            trials[jam || missing ? 2 : 1]++;
            return;
        }
        if (n.state == AUTONAV_SURVEYED) {
            assert(survey && !n.linear && !n.yaw_target && fabsf(remainderf(angle, 360)) <= 6);
            trials[3]++;
            return;
        }
        if (n.linear) {
            assert(!jam && !missing && !survey && verified);
            int center = bearing(angle);
            for (int j = -1; j <= 1; j++) {
                if (terrain[(center + j + 18) % 18] < 400) {
                    fprintf(stderr, "False opening: seed %u, bearing %.1f\n", key, (double)angle);
                    abort();
                }
            }
            assert(n.state == AUTONAV_PROBING && n.linear == AUTONAV_PROBE_LINEAR);
            trials[0]++;
            return;
        }
    }
    fprintf(stderr, "No decision for seed %u\n", key);
    abort();
}
int main(int argc, char **argv)
{
    unsigned count = argc > 1 ? (unsigned)strtoul(argv[1], NULL, 10) : 4096;
    unsigned first = argc > 2 ? (unsigned)strtoul(argv[2], NULL, 10) : 1;
    assert(count && count <= 1000000 && first && first <= UINT32_MAX - count);
    for (unsigned k = first; k < first + count; k++)
        run(k);
    if (count == 4096 && first == 1)
        assert(trials[0] > 1300 && trials[1] > 200 && trials[3] > 300);
    printf("PASS: %u terrain seeds from %u: %d verified openings, %d stops, %d fault stops, %d "
           "surveys\n",
           count, first, trials[0], trials[1], trials[2], trials[3]);
}
