/*
 * SPDX-License-Identifier: Apache-2.0
 * Dashboard and OTA transport over the Nordic UART Service
 */

#ifndef SMP_BT_H
#define SMP_BT_H

#include <stdbool.h>

struct bt_conn;
/* NUS LINK? reports the board selector and negotiated peripheral link. */
void smp_bt_link_info(struct bt_conn *conn, char mode);

int smp_bt_init(void);

/**
 * Check if BLE is connected
 *
 * @return true if a BLE connection is active
 */
bool smp_bt_is_connected(void);

/**
 * Pause BLE advertising (call before Xbox controller pairing)
 * Stops advertising to avoid dual-role conflicts
 */
void smp_bt_pause_advertising(void);

/**
 * Resume BLE advertising (call when Xbox controller disconnects)
 */
void smp_bt_resume_advertising(void);

#endif /* SMP_BT_H */
