/* SPDX-License-Identifier: Apache-2.0 */
#ifndef IR_PROBE_H
#define IR_PROBE_H
#include <stdbool.h>
#include <stdint.h>

#define PROBE_MAX_SAMPLES 300
#define PROBE_CYCLES 4
#define PROBE_STEP_US 2000

struct probe_timing {
    uint16_t tick_us;        /* TIMER2 period */
    uint16_t trigger_us;     /* compare within one tick */
    uint16_t phase_ticks;    /* every N ticks, toggle both emitters */
    uint16_t count;          /* DMA buffer entries, starts and ends with LED off */
    uint16_t on_us;          /* total high time per burst */
    uint8_t acquisition_us;
};

/* Codes 0 and 1 return complete OFF/ON/OFF traces. Otherwise the code is the
 * requested half-period in microseconds, with one late sample in each phase. */
static inline bool probe_plan(uint16_t code, struct probe_timing *t)
{
    if (code <= 1) {
        uint16_t tick = code ? 20 : 50;
        uint16_t n = PROBE_STEP_US / tick;
        *t = (struct probe_timing){tick, 2, n, 3*n, PROBE_STEP_US, code ? 10 : 40};
    } else {
        if (code < 100 || code > 2000) return false;
        *t = (struct probe_timing){code, code-48, 1, 2*PROBE_CYCLES+1, PROBE_CYCLES*code, 40};
    }
    return t->count <= PROBE_MAX_SAMPLES;
}

bool ir_probe_requested(void);
int ir_probe_run(void);
#endif
