/* SPDX-License-Identifier: Apache-2.0 */
#define main firmware_main
#include "main.c"
#undef main
void vp_run_main(void *a, void *b, void *c) { firmware_main(); }
