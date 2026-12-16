/* SPDX-License-Identifier: Apache-2.0 */
#include "heading_filter.h"
#include "mahony_filter.h"
#include "orientation.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
int main(void)
{
    float r, p, h;
    for (int i = 0; i < 360; i += 5) {
        float mx = cosf(deg_to_rad(i)), my = -sinf(deg_to_rad(i));
        mahony_get_euler_direct(0, 0, 9.81f, mx, my, .38f, &r, &p, &h);
        assert(fabsf(remainderf(h - i, 360)) < .001f);
        struct mag_calibration cal = {.valid = true,
                                      .offset_x = 1,
                                      .offset_y = -2,
                                      .scale_x = .5,
                                      .scale_y = 2,
                                      .scale_z = 1};
        float corrected = orientation_calc_heading(mx * 2 + 1, my / 2 - 2, .38f, r, p, &cal);
        assert(fabsf(remainderf(corrected - i, 360)) < .001f);
        float tilt = deg_to_rad(30);
        orientation_calc_roll_pitch(0, sinf(tilt), cosf(tilt), &r, &p);
        assert(fabsf(r - 30) < .001f && fabsf(p) < .001f);
        h = orientation_calc_heading(mx, my * cosf(tilt), -my * sinf(tilt), r, p, NULL);
        assert(fabsf(remainderf(h - i, 360)) < .001f);
    }
    for (int gain = 0; gain <= 1; gain++) {
        struct mahony_filter f;
        mahony_init(&f, 100, 2, .01f * gain);
        for (int i = 0; i < 600; i++) {
            mahony_update(&f, 0, 0, 1, .7071f, .7071f, 0);
            float a, b, c, d;
            mahony_get_quaternion(&f, &a, &b, &c, &d);
            assert(fabsf(a * a + b * b + c * c + d * d - 1) < .00001f);
        }
        mahony_get_euler(&f, &r, &p, &h);
        assert(fabsf(h - 315) < 1 && fabsf(r) < .1f && fabsf(p) < .1f);
        mahony_reset(&f);
        assert(f.q0 == 1 && f.q3 == 0 && !f.mag_ref_valid);
        for (int i = 0; i < 500; i++)
            mahony_update_accel_only(&f, 0, .5f, .8660254f);
        mahony_get_euler(&f, &r, &p, &h);
        assert(fabsf(r - 30) < .5f && fabsf(p) < .01f);
    }
    struct heading_filter f = {0};
    const float g[] = {0, 0, 9.81f}, north[] = {.22f, 1e-10f, .41f};
    assert(heading_step(&f, &heading_defaults, 100, 0, g, north));
    assert(f.theta >= 0 && f.theta < 360 && f.observation < 360);
    puts("PASS: tilted compass, calibrated 72 bearings, quaternion convergence and magnetic north "
         "rounding");
}
