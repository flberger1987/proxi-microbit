/* SPDX-License-Identifier: Apache-2.0 */
#include "heading_filter.h"
#include "hid_parser.h"
#include "ir_range.h"
#include "ir_probe.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

static void gamepad(void)
{
    struct xbox_input x;
    struct motor_cmd motor;
    const uint8_t sample[] = {0x91,0x7e,0x57,0x80,0x60,0x82,0x50,0x85,0,0,0,0,0,0,0,0};
    assert(!hid_parse_report(CONTROLLER_XBOX, sample, sizeof(sample), &x));
    assert(x.left_stick_x == -367 && x.right_stick_y == 1360 && x.dpad == XBOX_DPAD_NONE);
    hid_input_to_motor_cmd(&x, &motor);
    assert(!motor.linear && !motor.angular && !motor.emergency_stop);
    x = (struct xbox_input){.right_stick_x = -32768, .left_stick_y = -32768};
    hid_input_to_motor_cmd(&x, &motor);
    assert(motor.angular == -100 && motor.linear == 100);
    x.left_stick_x = 32767;
    hid_input_to_motor_cmd(&x, &motor);
    assert(motor.angular == 100);
    x.left_trigger = 1023;
    hid_input_to_motor_cmd(&x, &motor);
    assert(motor.angular == -100);
    x.right_trigger = 1023;
    hid_input_to_motor_cmd(&x, &motor);
    assert(motor.angular == 0);
    assert(hid_controller_name((const uint8_t *)"Xbox Wire", 9, true) == CONTROLLER_XBOX);
    assert(!hid_controller_name((const uint8_t *)"Xbox Wire", 9, false));
    assert(!hid_controller_name((const uint8_t *)"Xbox Fake", 9, true));
    assert(hid_report_reference_matches(CONTROLLER_XBOX, (uint8_t[]){1,1}, 2));
    assert(!hid_report_reference_matches(CONTROLLER_XBOX, (uint8_t[]){3,2}, 2));
    assert(!hid_report_reference_matches(CONTROLLER_XBOX, (uint8_t[]){2,1}, 2));
    for (unsigned len = 0; len < 16; ++len) {
        uint8_t truncated[16] = {0};
        assert(hid_parse_report(CONTROLLER_XBOX, truncated, len, &x) < 0);
    }
    uint8_t packet[] = {1, 1,128,0,0,0,128,0,128,0,0,255,3,7,0xc1,0x08,1};
    for (int id = 0; id <= 1; ++id) {
        assert(!hid_parse_report(CONTROLLER_XBOX, packet+id, 17-id, &x));
        assert(x.left_stick_x == 1 && x.left_stick_y == -32768 && x.right_trigger == 1023);
        assert(x.dpad == XBOX_DPAD_LEFT && hid_button_pressed(&x, XBOX_BTN_SHARE));
        hid_input_to_motor_cmd(&x, &motor);
        assert(motor.emergency_stop && motor.angular == 100 && motor.linear == 100);
    }
    packet[0] = 3;
    assert(hid_parse_report(CONTROLLER_XBOX, packet, 17, &x) < 0);
    packet[13] = 9;
    assert(hid_parse_report(CONTROLLER_XBOX, packet+1, 16, &x) < 0);
    uint8_t ds[10] = {0,128,128,128};
    assert(!hid_parse_report(CONTROLLER_DUALSENSE, ds, sizeof(ds), &x));
    assert(x.left_stick_x == -32768);
    assert(!hid_parse_report(CONTROLLER_XBOX, sample, 16, &x) && x.left_stick_x == -367);
}

static void compass(void)
{
    struct heading_filter f = {0};
    float a[] = {0,0,9.81f}, m[] = {.21f,.004f,.43f};
    assert(heading_step(&f, &heading_defaults, 100, 0, a, m));
    assert(f.theta > 358 && f.theta < 360);
    m[1] = -.004f;
    assert(heading_step(&f, &heading_defaults, 150, 0, a, m));
    assert(f.omega > 0 && (f.theta > 358 || f.theta < 2));
    assert(f.p00*f.p11 >= f.p01*f.p01);
    m[2] = .94f;
    assert(!heading_step(&f, &heading_defaults, 200, 0, a, m));
    m[2] = .43f;
    assert(heading_step(&f, &heading_defaults, 1000, 0, a, m) && f.omega == 0);
    assert(heading_step(&f, &heading_defaults, 1050, 80, a, m) && f.omega < 0);
    struct mag_calibration cal = {0};
    float low[] = {-.3f,-.5f,-.4f}, high[] = {.5f,.5f,.2f};
    assert(mag_fit(&cal, low, high) && fabsf(cal.scale_y-.8f) < .001f);
    high[0] = -.29f;
    assert(!mag_fit(&cal, low, high) && cal.valid && fabsf(cal.offset_x-.1f)<.001f);
}

static void infrared(void)
{
    struct ir_range range = {0};
    int16_t v = -1;
    assert(ir_reduce(&range, 200, 600, 400, &v) && v == 300);
    assert(ir_reduce(&range, 600, 400, 600, &v) && v == 0);
    assert(!ir_reduce(&range, 3400, 4095, 3400, &v) && range.level == 2);
    assert(ir_reduce(&range, 850, 1100, 850, &v) && v == 1000);
    for (int i = 0; i < 4; i++) assert(ir_reduce(&range, 850, 1100, 850, &v));
    assert(range.level == 2);
    assert(ir_reduce(&range, 850, 1100, 850, &v) && range.level == 1 && v == 1000);
    assert(ir_reduce(&range, 1700, 2200, 1700, &v) && v == 1000);
    range.level = 5;
    assert(!ir_reduce(&range, 4095, 4095, 4095, &v));
    assert(ir_reduce(&range, 50, 400, 50, &v) && v == 4095);
    /* 60 mV reflection, varying ambient. Idealized transfer, no optical model. */
    const double full[] = {150,300,600,1200,2400,3600};
    for (int ambient = 0; ambient <= 2900; ambient+=10) {
        bool ok = false;
        for (int attempt = 0; !ok && attempt < 4; ++attempt) {
            double lsb = full[range.level] / 4096;
            int off = fmin(4095, round(ambient / lsb));
            int on = fmin(4095, round((ambient + 60) / lsb));
            ok = ir_reduce(&range, off, on, off, &v);
        }
        assert(ok && fabs(v * 150.0 / 4096 - 60) <= .88);
    }
}

static void probe_timing(void)
{
    struct probe_timing t;
    for (unsigned code = 0; code <= 65535; code++) {
        bool valid = probe_plan(code, &t);
        assert(valid == (code <= 1 || (code >= 100 && code <= 2000)));
        if (!valid) continue;
        assert(t.count <= PROBE_MAX_SAMPLES && t.on_us <= 8000);
        assert(t.tick_us > t.trigger_us + t.acquisition_us + 3);
        if (code <= 1) {
            assert(t.tick_us * t.phase_ticks == 2000);
            assert(t.count == (code ? 300 : 120));
        } else {
            assert(t.tick_us == code && t.trigger_us + 48 == code);
            assert(t.on_us == code*4 && t.count == 9);
        }
    }
}

int main(void)
{
    probe_timing();
    gamepad();
    compass();
    infrared();
    puts("PASS: P12 timing, HID, heading, calibration, IR autorange and 291 ambient levels");
}
