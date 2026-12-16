/* SPDX-License-Identifier: Apache-2.0 */
#include "reset_trace.h"
#include "version.h"
#ifdef CONFIG_SOC_NRF52833
#include <zephyr/kernel.h>
#include <zephyr/fatal.h>
#include <zephyr/sys/reboot.h>
#include <hal/nrf_power.h>

/* Retained across warm resets only. Do not write flash from a fault handler.
 * Telemetry exposes only the counts, never addresses or exception frames. */
#define TRACE_MAGIC (0x50580000U ^ BUILD_NUMBER)
static __noinit volatile struct {
    uint32_t magic, inverse, boots, faults, cause, reason, pc, lr, fault_boot;
} reset_record;

void reset_trace_start(void)
{
    uint32_t cause = NRF_POWER->RESETREAS;
    NRF_POWER->RESETREAS = cause;
    if (!cause || reset_record.magic != TRACE_MAGIC || reset_record.inverse != ~TRACE_MAGIC) {
        reset_record.magic = TRACE_MAGIC;
        reset_record.inverse = ~TRACE_MAGIC;
        reset_record.boots = 0;
        reset_record.faults = 0;
        reset_record.fault_boot = 0;
        reset_record.reason = reset_record.pc = reset_record.lr = 0;
    }
    reset_record.cause = cause;
    reset_record.boots++;
}

unsigned reset_boots(void) { return reset_record.boots; }
unsigned reset_faults(void) { return reset_record.faults; }

void k_sys_fatal_error_handler(unsigned int reason, const struct arch_esf *esf)
{
    (void)arch_irq_lock();
    reset_record.reason = reason;
    reset_record.pc = esf ? esf->basic.pc : 0;
    reset_record.lr = esf ? esf->basic.lr : 0;
    reset_record.fault_boot = reset_record.boots;
    reset_record.faults++;
    __DSB();
    sys_reboot(SYS_REBOOT_COLD);
    CODE_UNREACHABLE;
}
#endif
