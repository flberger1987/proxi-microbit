/* SPDX-License-Identifier: Apache-2.0 */
#ifndef IR_RANGE_H
#define IR_RANGE_H
#include <stdbool.h>
#include <stdint.h>

enum { IR_RANGE_COUNT = 6, IR_LEFT = 0, IR_RIGHT = 1 };
struct ir_range { uint8_t level, quiet; int16_t eighth_mv; };
/* OFF, ON, OFF at one gain. Return false to repeat at lower gain or reject.
 * The output is scaled to the original 4x curve, limited to its ADC domain. */
bool ir_reduce(struct ir_range *range, uint16_t before, uint16_t on,
               uint16_t after, int16_t *value);
#endif
