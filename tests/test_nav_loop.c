/* SPDX-License-Identifier: Apache-2.0 */
/* Replay the real navigation, heading filter and yaw controller with a
 * hypothetical first-order turn motor and two front IR responses. */
#include "nav_core.h"
#include "heading_filter.h"
#include "yaw_controller.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>

static int run(float gain, float time_constant, int direction, bool survey)
{
    struct nav_core nav = {0};
    struct heading_filter h = {0};
    float angular = 0, angle = 0, start = 354;
    int pwm = 0;
    yaw_controller_init();
    yaw_controller_enable(true);
    for (unsigned step = 0; step < 11000; step++) {
        unsigned now = step * 10 + 100;
        float speed = abs(pwm) > 15 ? -gain * pwm : 0;
        angular += (speed - angular) * .01f / (speed ? time_constant : .2f);
        angle += angular * .01f;
        if (!(step % 5)) {
            float a = (start + angle + .35f * sinf(.15f * step)) * .01745329252f;
            float acc[] = {0, 0, 9.81f}, mag[] = {.22f * cosf(a), -.22f * sinf(a), .41f};
            bool valid = heading_step(&h, &heading_defaults, now, pwm, acc, mag);
            float offset = nav_delta(fmodf(start + angle + 720, 360),
                                     fmodf(start + direction * 40 + 360, 360));
            int d = fabsf(offset) <= 31 ? 490 : 180;
            struct nav_input in = {.now = now,
                                   .imu_ms = now,
                                   .ir_ms = now,
                                   .gravity = 1,
                                   .heading = h.theta,
                                   .magnetic = h.observation,
                                   .yaw = -h.omega,
                                   .imu_ok = valid,
                                   .left = d,
                                   .right = d,
                                   .fast_left = d,
                                   .fast_right = d,
                                   .stopped = abs(pwm) <= 15,
                                   .ir_ok = true};
            if (step == 0)
                nav_start(&nav, &in, survey);
            enum autonav_state prior = nav.state;
            nav_update(&nav, &in, 12);
            if (prior != nav.state && !nav.linear && !nav.yaw_target)
                yaw_controller_reset();
            yaw_controller_set_target(nav.yaw_target);
            if (survey)
                assert(nav.linear == 0);
            if (nav.state == AUTONAV_BLOCKED) {
                assert(nav.reason == NAV_STALLED && !nav.linear && !nav.yaw_target);
                return 0;
            }
            if (nav.state == AUTONAV_SURVEYED) {
                assert(survey && fabsf(nav_delta(fmodf(start + angle + 720, 360), start)) < 8);
                return 1;
            }
            if (nav.linear > 0) {
                assert(!survey && fabsf(offset) < 9 && nav.gap_size >= 3);
                return 1;
            }
        }
        if (!(step % 2))
            pwm = yaw_controller_update(-h.omega);
    }
    return -1;
}

int main(void)
{
    for (int dir = -1; dir <= 1; dir += 2) {
        assert(run(.40f, .60f, dir, false) == 1);
        assert(run(.31f, .90f, dir, false) == 1);
        assert(run(.47f, .40f, dir, false) == 1);
    }
    assert(run(.40f, .60f, 1, true) == 1);
    assert(run(0, .60f, 1, false) == 0);
    puts("PASS: closed-loop planner, Kalman filter and yaw controller with 3 simulated motor "
         "responses, sweep and jam");
}
