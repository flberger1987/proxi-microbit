/* SPDX-License-Identifier: Apache-2.0 */
#ifndef PROXI_BLE_KEYBOARD_H
#define PROXI_BLE_KEYBOARD_H
#include "keyboard_hid.h"
enum kb_phase {
    KB_IDLE,
    KB_SEARCH,
    KB_CONNECT,
    KB_AUTH,
    KB_DISCOVER,
    KB_LISTEN,
    KB_READY,
    KB_CLOSING,
    KB_QUEUED
};
enum hid_owner { HID_FREE, HID_PAD, HID_KEYBOARD };
bool hid_reserve(enum hid_owner owner);
void hid_release(enum hid_owner owner);
void kb_init(void (*action)(int));
int kb_pair(void);
void kb_cancel(void);
void kb_tick(void);
bool kb_block_motion(void);
bool kb_pairing(void);
int kb_status(void);
int kb_error(void);
unsigned kb_reports(void);
unsigned kb_rejected(void);
bool kb_activated(void);
void kb_require_neutral(void);
bool kb_saved(void);
int kb_display_code(void);
void kb_yield_scan(void);
#endif
