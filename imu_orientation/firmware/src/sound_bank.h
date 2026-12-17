/* SPDX-License-Identifier: Apache-2.0 */
#ifndef SOUND_BANK_H
#define SOUND_BANK_H
#include "robot_state.h"
#define SOUND_TICK_MS 5
/* Return frequency and duty per mille for one frame. A zero frequency is a rest. */
bool sound_frame(unsigned event, unsigned tick, unsigned volume, uint16_t *hz, uint16_t *duty);
#endif
