/* SPDX-License-Identifier: Apache-2.0 */
/* Check the same sensor-service and protocol code under address/UB sanitizers. */
#include <assert.h>
#include <stdio.h>
#include "../tools/mag_sim.c"

int main(void)
{
    struct mag_calibration cal = {
        .valid = true, .version = MAG_CAL_VERSION, .scale_x = 1, .scale_y = 1, .scale_z = 1};
    assert(load_profile("data", sizeof(cal), fetch, &cal) == 0 && saved.cal.valid);
    assert(load_profile("data", 2, fetch, &cal) == 0 && saved.cal.valid);

    struct mag_motor model = {
        .before = 120, .after = 50, .effect = {{180, 0, 0}, {0, 0, 0}, {0, 150, 0}}};
    assert(mag_motor_valid(&model));
    float field[] = {.21f, .1f, .42f};
    assert(mag_correct(&cal, &model, 100, 100, field) == MAG_LIMITED); /* combined norm exceeds 200 mG */
    assert(fabsf(field[0] - .21f) < .0001f);
    assert(mag_correct(&cal, &model, -50, 0, field) == MAG_STATIC_ONLY);
    assert(mag_correct(&cal, &model, 50, 0, field) == MAG_ADJUSTED);
    saved.enabled = saved.has_motor = 1;
    saved.motor = model;
    uint8_t flags;
    int16_t out[3];
    mag_fft_values(field, -50, 0, out, &flags);
    assert(!(flags & 4)); /* An excluded direction is valid static data. */
    mag_fft_values(field, 100, 100, out, &flags);
    assert(flags & 4);
    saved.enabled = saved.has_motor = 0;
    saved.motor = (struct mag_motor){0};
    assert(fabsf(field[0] - .12f) < .0001f);

    uint8_t bytes[128];
    int16_t m[] = {200, -50, 440}, acc[] = {0, 0, 1000};
    assert(sim_sample(m, acc, 0, 0, 0, bytes) == 88);
    assert(bytes[0] == 0xae && bytes[36] == 0xaf && bytes[56] == 0xb0);
    assert(sim_command("CAL"));
    assert(!sim_command("CAL"));
    for (unsigned i = 0; i < MAG_SAMPLES; i++) {
        assert(sim_sample(m, acc, 0, 0, 0, bytes) == 88);
    }
    assert(state == MAG_COVERAGE && saved.cal.valid && !stored);
    assert(sim_command("MTRAIN"));
    sim_sample(m, acc, 0, 0, 0, bytes);
    assert(state == MAG_BUSY);
    assert(sim_command("MTRAIN"));
    sim_sample(m, acc, 1, 0, 0, bytes);
    assert(state == MAG_TRAIN);
    sim_gap(4100);
    assert(state == MAG_INTERRUPTED);
    puts("PASS: magnetometer service, legacy v3, motion gate, compensation cap and timeout");
    return 0;
}
