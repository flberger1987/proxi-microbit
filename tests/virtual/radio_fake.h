/* SPDX-License-Identifier: Apache-2.0 */
#pragma once
#include "radio_types.h"
static struct bt_conn pad, cherry, dashboard = {9};
static bool bonded[16], drop;
static int releases;
#define bt_conn_auth_cb_register(cb) ((void)(cb), 0)
#define bt_conn_set_security(c, l) 0
#define bt_conn_get_security(c) 1
#define bt_conn_get_dst(c) (&(c)->addr)
#define bt_conn_unref(c) (++releases)
#define bt_conn_disconnect(c, r) (drop = true, 0)
#define bt_addr_le_eq(a, b) (*(a) == *(b))
#define bt_addr_le_copy(a, b) (*(a) = *(b))
#define bt_le_bond_exists(i, a) bonded[*(a)]
#define bt_unpair(i, a) (bonded[*(a)] = false, 0)
#define bt_gatt_discover(c, p) ((void)(c), (void)(p), 0)
#define bt_gatt_read(c, p) ((void)(c), (void)(p), 0)
#define bt_gatt_subscribe(c, p) ((void)(c), (void)(p), 0)
#define bt_le_scan_start(o, f) ((void)(f), 0)
#define bt_le_scan_stop() 0
#define bt_data_parse(b, f, t) f(&(b)->name, t)
#define bt_conn_le_create(a, b, c, d) (*(d) = (*(a) == 4 ? &cherry : &pad), (*(d))->addr = *(a), 0)
#define bt_conn_auth_cb_overlay(c, cb) ((void)(c), (void)(cb), 0)
#define bt_gatt_write_without_response(c, h, p, n, sign) ((void)(c), (void)(h), (void)(p), 0)
