/* SPDX-License-Identifier: Apache-2.0 */
#include "reset_trace.h"
#include "version.h"
#include <zephyr/kernel.h>
#include <stdio.h>
/* Milliseconds since the application reset hook. Store the first event
 * only, including across dashboard disconnects. -1 means not seen yet. */
static uint32_t clock_offset;
static atomic_t marks[BOOT_VER + 1];

void boot_point_record(enum boot_point point)
{
    atomic_cas(&marks[point], 0, (atomic_val_t)(k_uptime_get_32() + clock_offset + 1U));
}

__attribute__((noinline)) int boot_report(char *out, size_t capacity)
{
    int ms[BOOT_VER + 1];
    for (unsigned i = 0; i <= BOOT_VER; ++i)
        ms[i] = (int)((uint32_t)atomic_get(&marks[i]) - 1U);
    return snprintf(out, capacity, "BOOT:1,%d,%d,%d,%d,%d,%d\r\n",
                    ms[BOOT_MAIN], ms[BOOT_ADV], ms[BOOT_READY],
                    ms[BOOT_LINK], ms[BOOT_NOTIFY], ms[BOOT_VER]);
}

#ifdef CONFIG_SOC_NRF52833
#include <zephyr/fatal.h>
#include <zephyr/sys/reboot.h>
#include <hal/nrf_power.h>
#include <hal/nrf_timer.h>

#ifdef CONFIG_SOC_EARLY_RESET_HOOK
/* Cortex-M calls this hook before the stack and data sections are ready.
 * TIMER3 is unused until the optional IR probe, which starts after main.
 * Use only immediate/register operations. No stack, interrupts or RAM. */
BUILD_ASSERT(NRF_TIMER3_BASE == 0x4001a000UL);
BUILD_ASSERT(offsetof(NRF_TIMER_Type, BITMODE) == 0x508);
BUILD_ASSERT(offsetof(NRF_TIMER_Type, PRESCALER) == 0x510);
BUILD_ASSERT(!DT_NODE_HAS_STATUS(DT_NODELABEL(timer3), okay));
__attribute__((naked, used)) void soc_early_reset_hook(void)
{
    __asm__ volatile (
        "ldr r0, =0x4001a000\n"
        "movs r1, #1\n"
        "str r1, [r0, #4]\n"       /* stop */
        "movs r2, #0\n"
        "str r2, [r0, #0x504]\n"   /* timer mode */
        "movs r2, #3\n"
        "str r2, [r0, #0x508]\n"   /* 32 bits */
        "movs r2, #4\n"
        "str r2, [r0, #0x510]\n"   /* 1 MHz */
        "str r1, [r0, #12]\n"      /* clear */
        "str r1, [r0]\n"           /* start */
        "bx lr\n");
}
#endif

/* Retained across warm resets only. Do not write flash from a fault handler.
 * Telemetry exposes only the counts, never addresses or exception frames. */
static __noinit volatile struct {
    uint32_t magic, inverse, boots, faults, cause, reason, pc, lr, fault_boot;
} reset_record;

void reset_trace_start(void)
{
#ifdef CONFIG_SOC_EARLY_RESET_HOOK
    /* Bridge the pre-kernel interval to uptime, then release TIMER3. */
    NRF_TIMER3->TASKS_CAPTURE[0] = 1;
    uint32_t us = NRF_TIMER3->CC[0];
    NRF_TIMER3->TASKS_STOP = 1;
    NRF_TIMER3->TASKS_CLEAR = 1;
    clock_offset = us / 1000U - k_uptime_get_32();
#endif
    /* Avoid embedding a second copy of the build number in code under LTO. */
    uint32_t magic = *(const volatile uint32_t *)&proxi_release.trace_magic;
    uint32_t cause = NRF_POWER->RESETREAS;
    NRF_POWER->RESETREAS = cause;
    if (!cause || reset_record.magic != magic || reset_record.inverse != ~magic) {
        reset_record.magic = magic;
        reset_record.inverse = ~magic;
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
