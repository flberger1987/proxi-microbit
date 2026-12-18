/*
 * SPDX-License-Identifier: Apache-2.0
 * Dashboard and OTA transport over the Nordic UART Service
 */

#include "dance.h"
#include "bench.h"
#include "fft_service.h"
#include "mag_fft.h"
#include "smp_bt.h"
#include "reset_trace.h"
#include "ble_output.h"
#include "ota_update.h"

#include <zephyr/kernel.h>
#include <zephyr/bluetooth/bluetooth.h>
#include <zephyr/bluetooth/conn.h>
#include <zephyr/bluetooth/gatt.h>
#include <zephyr/sys/printk.h>
#include <zephyr/settings/settings.h>
#include <zephyr/bluetooth/services/nus.h>
#include <zephyr/sys/crc.h>
#include <stdio.h>
#ifdef CONFIG_SOC_NRF52833
#include <nrfx.h>
#endif

/* Track connection state */
static struct bt_conn *current_conn;
static volatile bool ble_connected;

/* Work item to restart advertising after connection (avoids callback issues) */
static struct k_work_delayable adv_restart_work;

/* A public, stable selector, not a credential. Keep BT_PRIVACY enabled
 * for Xbox identity key distribution and simultaneous active HID scans.
 * The nRF52833 transmits the 32-bit field in little-endian order. */
static struct {
    uint8_t service[16];
    uint32_t id;
} beacon = { .service = { BT_UUID_NUS_SRV_VAL } };

static const struct bt_data ad[] = {
    BT_DATA_BYTES(BT_DATA_FLAGS, (BT_LE_AD_GENERAL | BT_LE_AD_NO_BREDR)),
    BT_DATA(BT_DATA_SVC_DATA128, (const uint8_t *)&beacon, sizeof(beacon)),
    BT_DATA(BT_DATA_NAME_COMPLETE, CONFIG_BT_DEVICE_NAME, sizeof(CONFIG_BT_DEVICE_NAME) - 1),
};

_Static_assert(3 + 2 + sizeof(beacon) + 2 + sizeof(CONFIG_BT_DEVICE_NAME) - 1 <= 31,
               "Primary advertising payload too large");
/* 32 units of 625 us give a 20 ms connectable advertising interval. */
#define PROXI_ADV BT_LE_ADV_PARAM(BT_LE_ADV_OPT_CONN, 32, 32, NULL)

void smp_bt_link_info(struct bt_conn *conn, char mode)
{
    struct bt_conn_info info;
    if (bt_conn_get_info(conn, &info) || info.role != BT_CONN_ROLE_PERIPHERAL)
        return;
    char text[64];
    int n = snprintf(text, sizeof(text), "LINK:1,%08X,%u,%u,%u,%u,%c\r\n",
                     (unsigned)beacon.id, (unsigned)info.le.interval_us,
                     info.le.latency, info.le.timeout, bt_gatt_get_mtu(conn), mode);
    if (n > 0 && n < sizeof(text))
        bt_nus_send(conn, text, n);
}

/* Track if advertising is paused (for Xbox Controller scanning) */
static volatile bool adv_paused;

/* Restart advertising work handler */
static void adv_restart_handler(struct k_work *work)
{
    ARG_UNUSED(work);

    /* Don't restart if advertising is paused (Xbox scan in progress) */
    if (adv_paused || ble_connected) {
        return;
    }

    int err = bt_le_adv_start(PROXI_ADV, ad, ARRAY_SIZE(ad), NULL, 0);
    if (err && err != -EALREADY) {
        printk("BLE: Advertising restart failed (err %d)\n", err);
        k_work_reschedule(&adv_restart_work, K_MSEC(err == -ENOMEM ? 100 : 900));
    }
}

static void connected(struct bt_conn *conn, uint8_t err)
{
    /* Only handle peripheral connections (dashboard connecting to us).
     * Ignore central connections (us connecting to Xbox controller).
     */
    struct bt_conn_info info;
    if (bt_conn_get_info(conn, &info) || info.role != BT_CONN_ROLE_PERIPHERAL) return;

    if (err) {
        printk("BLE: Dashboard connection failed (err %u)\n", err);
        k_work_reschedule(&adv_restart_work,K_MSEC(300));
        return;
    }

    boot_point_record(BOOT_LINK);
    current_conn = bt_conn_ref(conn);
    ble_connected = true;
    printk("BLE: Dashboard connected\n");

    /* Notify OTA subsystem of connection */
    ota_on_connect();

    /* Reserve the second link for the gamepad. */
    k_work_cancel_delayable(&adv_restart_work);
}

static void disconnected(struct bt_conn *conn, uint8_t reason)
{
    if (conn != current_conn) return;

    printk("BLE: Dashboard disconnected (reason %u)\n", reason);

    /* Notify OTA subsystem of disconnection (may suspend transfer) */
    dance_cancel();
    bench_cancel();
    fft_abort(FFT_LINK);
    ble_output_drop_ota_queue();
    ota_on_disconnect();

    if (current_conn) {
        bt_conn_unref(current_conn);
        current_conn = NULL;
    }
    ble_connected = false;

    /* Let the stack recycle the link, then advertise one interval later. */
    k_work_reschedule(&adv_restart_work, K_MSEC(20));
}

BT_CONN_CB_DEFINE(conn_callbacks) = {
    .connected = connected,
    .disconnected = disconnected,
};

int smp_bt_init(void)
{
    int err;

#ifdef CONFIG_SOC_NRF52833
    uint32_t words[] = {NRF_FICR->DEVICEID[0], NRF_FICR->DEVICEID[1]};
    beacon.id = crc32_ieee((const uint8_t *)words, sizeof(words));
#else
    beacon.id = 0x1234abcdU; /* Virtual board */
#endif

    /* Initialize work item for delayed advertising restart */
    k_work_init_delayable(&adv_restart_work, adv_restart_handler);

    /* Initialize Bluetooth */
    err = bt_enable(NULL);
    if (err) {
        printk("BLE: bt_enable failed (err %d)\n", err);
        return err;
    }

    /* Load persistent settings (including bond info) */
    err = settings_load();
    if (err) {
        printk("BLE: settings_load failed (err %d)\n", err);
        /* Continue anyway - bonding just won't be persistent */
    }

    /* Start advertising */
    err = bt_le_adv_start(PROXI_ADV, ad, ARRAY_SIZE(ad), NULL, 0);
    if (err) {
        printk("BLE: Advertising failed to start (err %d)\n", err);
        return err;
    }

    boot_point_record(BOOT_ADV);
    return 0;
}

bool smp_bt_is_connected(void)
{
    return ble_connected;
}

void smp_bt_pause_advertising(void)
{
    int err;

    if (adv_paused) {
        return;
    }

    /* Cancel any pending restart work */
    k_work_cancel_delayable(&adv_restart_work);

    err = bt_le_adv_stop();
    if (err && err != -EALREADY) {
        printk("BLE: Failed to stop advertising (err %d)\n", err);
    } else {
        adv_paused = true;
    }
}

void smp_bt_resume_advertising(void)
{
    if (!adv_paused) {
        return;
    }

    adv_paused = false;
    if (ble_connected) return;

    /* Schedule advertising restart with small delay */
    k_work_schedule(&adv_restart_work, K_MSEC(100));
}
