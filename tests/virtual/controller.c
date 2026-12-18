/* SPDX-License-Identifier: Apache-2.0 */
#include "zephyr_host.h"
#undef bt_conn_unref
#include "radio_fake.h"
#include "ble_keyboard.c"
#include "ble_central.c"

static void attribute(int handle, int uuid, void *data)
{
    struct bt_gatt_attr attr = {handle, uuid, data};
    discovery.func(&pad, handle ? &attr : NULL, &discovery);
}
void vp_pad(bool active)
{
    if (!active) {
        if (controller)
            disconnected(&pad, 8);
        return;
    }
    if (controller)
        return;
    if (phase == IDLE && ble_central_start_scan())
        return;
    if (phase != SCAN)
        return;
    int a = 1;
    struct net_buf_simple xbox = {
        {BT_DATA_NAME_COMPLETE, (uint8_t *)"Xbox Wireless Controller", 24}};
    scanned(&a, 0, BT_GAP_ADV_TYPE_ADV_IND, &xbox);
    if (!controller)
        return;
    connected(&pad, 0);
    bonded[a] = true;
    security_changed(&pad, 2, 0);
    attribute(10, 0, &(struct bt_gatt_service_val){30});
    attribute(11, 0, &(struct bt_gatt_chrc){BT_UUID_HIDS_REPORT, 16, 12});
    attribute(0, 0, NULL);
    attribute(13, BT_UUID_GATT_CCC, NULL);
    attribute(14, BT_UUID_HIDS_REPORT_REF, NULL);
    attribute(0, 0, NULL);
    read_ref.func(&pad, 0, &read_ref, (uint8_t[]){1, 1}, 2);
    subscription.subscribe(&pad, 0, &subscription);
    assert(phase == WAIT_INPUT);
}
void vp_notify(const uint8_t *p, int n)
{
    if (phase == WAIT_INPUT || ble_central_is_connected())
        notify(&pad, &subscription, p, n);
    if (save_work.pending) {
        save_work.pending = false;
        save_work.fn(NULL);
    }
}

#include "keyboard_fixture.h"
void vp_kb(int code)
{
    if (code == -2 && kb_status() == KB_READY) {
        ks.notify(&cherry, &ks, NULL, 0); /* Lost notification subscription. */
        return;
    }
    if (code < 0) {
        if (kb_status() == KB_READY)
            kb_disconnected(&cherry, 19);
        return;
    }
    if (kb_status() == KB_SEARCH)
        kb_fixture(true);
    if (kb_status() == KB_READY) {
        if (code > 65535) {
            uint8_t chord[8] = {0, 0, (uint8_t)code, (uint8_t)(code >> 16)};
            ks.notify(&cherry, &ks, chord, sizeof(chord));
        } else if (code > 255) {
            uint8_t report[8] = {(uint8_t)(code >> 8), 0, (uint8_t)code};
            ks.notify(&cherry, &ks, report, sizeof(report));
        } else
            kb_key((uint8_t)code);
    }
}
