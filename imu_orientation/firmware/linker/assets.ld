/* SPDX-License-Identifier: Apache-2.0 */
/* Immediately after the interrupt vectors. Keep the release and the
 * fixed-size audio, dance and display tables on a single erase page. */
. = ALIGN(4);
__proxi_release_start = .;
KEEP(*(.rodata.proxi_release))
__proxi_release_end = .;
*(.rodata.help.*)
*(.rodata.bank .rodata.dances .rodata.dance_floor)
*(SORT_BY_NAME(.rodata.pitch.*))
*(.rodata.lights.* .rodata.motifs.*)
*(SORT_BY_NAME(.rodata.*_animation))
*(SORT_BY_NAME(.rodata.face_*))
*(SORT_BY_NAME(.rodata.img_*))
*(.rodata.mb_font .rodata.two_over_pi)
*(.rodata.DOUBLE_POW5_TABLE .rodata.DOUBLE_POW5_INV_SPLIT2)
*(SORT_BY_NAME(.rodata.phrase_*))
__proxi_assets_end = .;
ASSERT(__proxi_release_start == __rom_start_address + 256, "Unexpected vector table size");
ASSERT(__proxi_release_end - __proxi_release_start == 32, "Proxi release record missing");
ASSERT(__proxi_assets_end - __rom_start_address <= 4096, "Proxi assets exceed first page");
. = MAX(., __rom_start_address + 4096);
