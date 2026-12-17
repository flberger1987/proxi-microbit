/* SPDX-License-Identifier: Apache-2.0 */
#ifndef IR_PROFILE_H
#define IR_PROFILE_H
#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

#define IR_MODES 4
#define IR_NODES 6
#define IR_FIT_NODES 17
struct ir_curve {
    /* Both bounds zero: original six-node 150 mV profile.
     * Otherwise 17 equidistant nodes with signed ADC background removed,
     * encoded in units of 1/8 mV, covering all six gain ranges. */
    uint16_t first_mm, last_mm;
    uint16_t raw[2][IR_FIT_NODES];
};
struct ir_mode {
    uint16_t settle_us;
    uint8_t cycles, id;
    bool calibrated;
    struct ir_curve curve;
    uint32_t generation;
};
void ir_profile_load(void);
void ir_profile_snapshot(struct ir_mode *mode);
bool ir_profile_current(uint32_t generation);
uint16_t ir_calibrated_mm(const struct ir_curve *curve, int side, uint16_t raw);
int ir_profile_command(const char *cmd, bool idle, char *out, size_t cap);
#endif
