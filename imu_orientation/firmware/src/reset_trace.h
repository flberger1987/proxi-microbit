/* SPDX-License-Identifier: Apache-2.0 */
#ifndef PROXI_RESET_TRACE_H
#define PROXI_RESET_TRACE_H
#ifdef CONFIG_SOC_NRF52833
void reset_trace_start(void);
unsigned reset_boots(void);
unsigned reset_faults(void);
#else
static inline void reset_trace_start(void) {}
static inline unsigned reset_boots(void) { return 1; }
static inline unsigned reset_faults(void) { return 0; }
#endif
#endif
