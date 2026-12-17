/* SPDX-License-Identifier: Apache-2.0 */
#include "ir_range.h"

bool ir_reduce(struct ir_range *range, uint16_t before, uint16_t on,
               uint16_t after, int16_t *value)
{
    /* 4x / ADC gain. Corresponds to 150, 300, 600, 1200, 2400, 3600 mV. */
    static const uint8_t scale[IR_RANGE_COUNT] = {1, 2, 4, 8, 16, 24};
    unsigned level = range->level;
    if (level >= IR_RANGE_COUNT) return false;
    unsigned peak = before > after ? before : after;
    if (on > peak) peak = on;

    /* Widen immediately. Hysteresis avoids repeatedly crossing a range edge.
     * On clipping the true peak is unknown. Skip one level to bound retries. */
    if (peak >= 3900 && level + 1 < IR_RANGE_COUNT) {
        range->level += (peak >= 4095 && level + 2 < IR_RANGE_COUNT) ? 2 : 1;
        range->quiet = 0;
        return false;
    }
    if (peak >= 4095) return false;
    if (level && peak * scale[level] <= 3000U * scale[level-1]) {
        if (++range->quiet >= 6) {
            --range->level;  /* Takes effect on the next complete triplet. */
            range->quiet = 0;
        }
    } else {
        range->quiet = 0;
    }
    /* Bracket the reflection to cancel a linear change in ambient light.
     * Keep half-count resolution until after gain normalization. */
    int32_t twice = (2 * (int32_t)on - before - after) * scale[level];
    /* Use the gain of this OFF/ON/OFF packet, even when the next packet
     * has just been scheduled for a different range. */
    range->eighth_mv = twice > 0 ? (int16_t)((twice * 1200 + 4096) / 8192) : 0;
    int32_t normalized = (twice + 1) / 2;
    *value = normalized <= 0 ? 0 : (normalized > 4095 ? 4095 : normalized);
    return true;
}
