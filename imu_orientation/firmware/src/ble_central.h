/* SPDX-License-Identifier: Apache-2.0 */
#ifndef BLE_CENTRAL_H
#define BLE_CENTRAL_H

#include "hid_parser.h"

struct ble_central_callbacks {
    void (*connected)(void);
    void (*disconnected)(void);
    void (*input_received)(const struct xbox_input *input);
    void (*invalid_input)(void);
};

int ble_central_init(const struct ble_central_callbacks *callbacks);
int ble_central_status(char *buf, size_t size);
bool ble_waiting_input(void);
bool ble_stationary_tools_allowed(void);
void ble_prioritize_keyboard(void);
int ble_central_scan_xbox(void);
bool robot_request_pairing(char device);
int ble_central_start_scan(void);   /* Physical button opens pairing for 30 s. */
int ble_central_stop_scan(void);    /* Also cancels a connection in progress. */
int ble_central_disconnect(void);
int ble_central_forget_gamepads(void);
bool ble_central_is_connected(void);
bool ble_central_is_xbox(void);
int ble_central_start_reconnect(void);
bool ble_central_has_bonded_controller(void);

#endif
