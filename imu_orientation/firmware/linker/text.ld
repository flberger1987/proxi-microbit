/* SPDX-License-Identifier: Apache-2.0 */
/* Anchors are relative to the beginning of XIP code, one page into
 * either slot. Small growth uses the gap before the next anchor. Larger
 * sections may borrow space from the following groups, never overlap.
 * Assembly and compiler helpers in .text already precede these groups. */
#define PROXI_ANCHOR(label, offset) \
    . = MAX(., __text_region_start + offset); \
    label = .;

PROXI_ANCHOR(__proxi_controls, 0x1a60)
*(.text.on_controller_input .text.on_controller_input.*)
/* Place the boot probes in existing gaps before the next anchor. */
*(.text.boot_point_record*)
PROXI_ANCHOR(__proxi_ota, 0x2130)
*(.text.ota_work_handler .text.ota_work_handler.*)
*(.text.soc_early_reset_hook)
PROXI_ANCHOR(__proxi_main, 0x29a0)
*(.text.main .text.main.*)
PROXI_ANCHOR(__proxi_commands, 0x4ee0)
*(.text.nus_received .text.nus_received.*)
PROXI_ANCHOR(__proxi_sensors, 0x66c0)
*(.text.sensor_thread_fn*)
PROXI_ANCHOR(__proxi_drive, 0x82e8)
*(.text.motor_thread_fn*)
*(.text.autonav_thread_fn*)
PROXI_ANCHOR(__proxi_outputs, 0x9260)
*(.text.telemetry_thread_fn*)
*(.text.audio_thread_fn*)
*(.text.ir_thread_fn*)
*(.text.boot_report*)
PROXI_ANCHOR(__proxi_core_start, 0xa500)
*(SORT_BY_ALIGNMENT(SORT_BY_NAME(.text.*)))
/* Contain small changes before the device tables and constants. */
PROXI_ANCHOR(__proxi_core_end, 0x38450)
#undef PROXI_ANCHOR
