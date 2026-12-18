/* SPDX-License-Identifier: Apache-2.0 */
/* Gamepad HOGP session. The keyboard has a separate connection and discovery. */
#include "ble_keyboard.h"
#include "reset_trace.h"
#include <stdio.h>
#include "ble_central.h"
#include "smp_bt.h"

#include <zephyr/kernel.h>
#include <zephyr/bluetooth/bluetooth.h>
#include <zephyr/bluetooth/conn.h>
#include <zephyr/bluetooth/gatt.h>
#include <zephyr/bluetooth/hci.h>
#include <zephyr/settings/settings.h>
#include <string.h>

enum phase {
    IDLE,
    SCAN,
    CONNECTING,
    SECURING,
    SERVICE,
    CHARACTERISTICS,
    DESCRIPTORS,
    REFERENCE,
    SUBSCRIBING,
    WAIT_INPUT,
    READY,
    CLOSING
};
static atomic_t phase, radio_owner, pad_error, input_count, successes;
bool hid_reserve(enum hid_owner owner) { return atomic_cas(&radio_owner, HID_FREE, owner); }
void hid_release(enum hid_owner owner) { (void)atomic_cas(&radio_owner, (int)owner, HID_FREE); }
bool ble_waiting_input(void) { return atomic_get(&phase) == WAIT_INPUT; }
/* Waiting for the first encrypted report must not lock IR or audio.
 * This check never authorizes a motor command or changes the pad state. */
bool ble_stationary_tools_allowed(void)
{
    enum robot_state state = robot_get_state();
    return state == ROBOT_STATE_IDLE || state == ROBOT_STATE_CONNECTED ||
           (state == ROBOT_STATE_PAIRING && ble_waiting_input());
}

int ble_central_status(char *buf, size_t size)
{
    return snprintf(buf, size, "HID:%d,%d,%d,%d,%u,%u,%u,%u,%u,%u,%u,%u,%u\r\n", (int)atomic_get(&phase),
                    kb_status(), (int)atomic_get(&pad_error), kb_error(),
                    (unsigned)atomic_get(&input_count), (unsigned)atomic_get(&successes),
                    (unsigned)ble_central_has_bonded_controller(), (unsigned)kb_saved(),
                    kb_reports(), kb_rejected(), (unsigned)kb_activated(),
                    reset_boots(), reset_faults());
}
static struct bt_conn *controller;
static struct ble_central_callbacks callbacks;
static enum controller_type profile;
/* Only BUTTON may authorize the second, physical key-repair gesture. */
enum scan_origin { BACKGROUND, BUTTON, DASHBOARD };
static enum scan_origin manual;
static bool retry, save_on_input;
static bool logged_layout;
/* A failed encryption attempt alone must never delete a key. Only another
 * physical pairing request in the next 90 s authorizes this exact Xbox peer. */
static bt_addr_le_t stale_peer;
static uint32_t stale_since;
static atomic_t repair_pending;
static bool repair_scan;
#define REPAIR_WINDOW_MS 90000U
static unsigned adv_count, response_count;
static struct k_work_delayable timeout_work, reconnect_work, save_work;

/* Zephyr also stores bonds for other roles. Remember only confirmed HID peers.
 * A reconnect must match both the identity and an existing Bluetooth bond. */
#define GAMEPADS_KEY "proxi/gamepads1"
struct gamepad {
    bt_addr_le_t addr;
    uint8_t type;
};
static struct gamepad gamepads[CONFIG_BT_MAX_PAIRED];
static struct gamepad pending_save;

static enum controller_type known_profile(const bt_addr_le_t *addr)
{
    for (size_t i = 0; i < ARRAY_SIZE(gamepads); i++) {
        if (gamepads[i].type && bt_addr_le_eq(addr, &gamepads[i].addr) &&
            bt_le_bond_exists(BT_ID_DEFAULT, addr)) {
            return gamepads[i].type;
        }
    }
    return CONTROLLER_UNKNOWN;
}

bool ble_central_has_bonded_controller(void)
{
    for (size_t i = 0; i < ARRAY_SIZE(gamepads); i++) {
        if (gamepads[i].type && bt_le_bond_exists(BT_ID_DEFAULT, &gamepads[i].addr)) {
            return true;
        }
    }
    return false;
}

/* Write outside the Bluetooth RX thread, only on changes. */
static void save_gamepad(struct k_work *work)
{
    ARG_UNUSED(work);
    struct gamepad pad = pending_save;
    if (!bt_le_bond_exists(BT_ID_DEFAULT, &pad.addr))
        return;
    if (known_profile(&pad.addr) == pad.type)
        return;
    for (size_t i = 0; i < ARRAY_SIZE(gamepads); i++) {
        if (!gamepads[i].type || !bt_le_bond_exists(BT_ID_DEFAULT, &gamepads[i].addr) ||
            bt_addr_le_eq(&gamepads[i].addr, &pad.addr)) {
            gamepads[i] = pad;
            int err = settings_save_one(GAMEPADS_KEY, gamepads, sizeof(gamepads));
            if (err)
                printk("HID: Cannot save controller (%d)\n", err);
            else
                printk("HID: Controller profile saved\n");
            break;
        }
    }
}

static void idle(void)
{
    hid_release(HID_PAD);
    k_work_cancel_delayable(&timeout_work);
    if (robot_get_state() == ROBOT_STATE_PAIRING)
        robot_set_state(ROBOT_STATE_IDLE);
    smp_bt_resume_advertising();
    atomic_set(&phase, IDLE);
    if (retry && ble_central_has_bonded_controller()) {
        k_work_reschedule(&reconnect_work, K_SECONDS(2));
    }
}

static int close_link(void)
{
    if (!controller)
        return -ENOTCONN;
    if (atomic_set(&phase, CLOSING) == CLOSING)
        return 0;
    return bt_conn_disconnect(controller, BT_HCI_ERR_REMOTE_USER_TERM_CONN);
}

static void failed(int err)
{
    atomic_set(&pad_error, err);
    printk("HID: Failed at step %ld (%d)\n", (long)atomic_get(&phase), err);
    close_link();
}

/* Each CCC must belong to its own Report characteristic. Discover ALL
 * declarations so even non-report characteristics delimit the range. */
struct report {
    uint16_t value, end, ccc, reference;
};
static struct report reports[8];
static size_t report_count, index_now;
static uint16_t service_end, report_map, control_point;
static uint16_t map_bytes;
static struct bt_gatt_discover_params discovery;
static struct bt_gatt_read_params read_ref;
static struct bt_gatt_subscribe_params subscription;
static const struct bt_uuid_16 hid_service = BT_UUID_INIT_16(BT_UUID_HIDS_VAL);

static uint8_t notify(struct bt_conn *conn, struct bt_gatt_subscribe_params *params,
                      const void *data, uint16_t len)
{
    ARG_UNUSED(params);
    if (conn != controller || atomic_get(&phase) == CLOSING)
        return BT_GATT_ITER_STOP;
    if (!data) {
        failed(-ENOTCONN);
        return BT_GATT_ITER_STOP;
    }
    int current = atomic_get(&phase);
    if ((current == WAIT_INPUT || current == READY) && robot_get_state() != ROBOT_STATE_OTA) {
        struct xbox_input input;
        if (!hid_parse_report(profile, data, len, &input)) {
            atomic_inc(&input_count);
            if (current == WAIT_INPUT) {
                if (!atomic_cas(&phase, WAIT_INPUT, READY))
                    return BT_GATT_ITER_STOP;
                k_work_cancel_delayable(&timeout_work);
                atomic_set(&pad_error, 0);
                atomic_inc(&successes);
                robot_set_state(ROBOT_STATE_CONNECTED);
                callbacks.connected();
                printk("HID: First valid input (%u bytes)\n", len);
            }
            if (save_on_input) {
                /* Do not remember devices that only advertised a matching name. */
                save_on_input = false;
                pending_save.type = profile;
                bt_addr_le_copy(&pending_save.addr, bt_conn_get_dst(conn));
                k_work_reschedule(&save_work, K_MSEC(250));
            }
            callbacks.input_received(&input);
        } else {
            /* A malformed report may be the only release for a held button. */
            if (current == READY && callbacks.invalid_input)
                callbacks.invalid_input();
            if (!logged_layout) {
                printk("HID: Unexpected input size or layout (%u bytes)\n", len);
                logged_layout = true;
            }
        }
    }
    return BT_GATT_ITER_CONTINUE;
}

static void subscribed(struct bt_conn *conn, uint8_t err, struct bt_gatt_subscribe_params *params)
{
    if (conn != controller || atomic_get(&phase) != SUBSCRIBING)
        return;
    if (err || robot_get_state() == ROBOT_STATE_OTA) {
        failed(err ? err : -EBUSY);
        return;
    }
    k_work_cancel_delayable(&timeout_work);
    save_on_input = manual;
    logged_layout = false;
    if (!atomic_cas(&phase, SUBSCRIBING, WAIT_INPUT))
        return;
    atomic_set(&pad_error, 0);
    /* A CCC write alone is not proof of an operational Xbox session. */
    if (profile == CONTROLLER_XBOX && control_point) {
        uint8_t awake = 1; /* HID Control Point: Exit Suspend. */
        (void)bt_gatt_write_without_response(conn, control_point, &awake, 1, false);
    }
    hid_release(HID_PAD);
    k_work_reschedule(&timeout_work, K_SECONDS(160));
    smp_bt_resume_advertising();
    printk("HID: Subscribed, waiting for input on 0x%04x\n", params->value_handle);
}

static void subscribe_input(struct bt_conn *conn)
{
    struct report *r = &reports[index_now];
    atomic_set(&phase, SUBSCRIBING);
    subscription = (struct bt_gatt_subscribe_params){
        .notify = notify,
        .subscribe = subscribed,
        .min_security = BT_SECURITY_L2,
        .value_handle = r->value,
        .ccc_handle = r->ccc,
        .value = BT_GATT_CCC_NOTIFY,
    };
    /* Re-discover on every connection, including after a firmware change. */
    atomic_set_bit(subscription.flags, BT_GATT_SUBSCRIBE_FLAG_VOLATILE);
    int err = bt_gatt_subscribe(conn, &subscription);
    if (err)
        failed(err);
}

static void try_report(struct bt_conn *conn);
static uint8_t reference_read(struct bt_conn *conn, uint8_t err, struct bt_gatt_read_params *params,
                              const void *data, uint16_t length)
{
    ARG_UNUSED(params);
    if (conn != controller || atomic_get(&phase) != REFERENCE)
        return BT_GATT_ITER_STOP;
    if (!err && data && length == 2) {
        const uint8_t *ref = data;
        printk("HID: Report id=%u type=%u\n", ref[0], ref[1]);
    } else
        printk("HID: Report reference error=%u len=%u\n", err, length);
    if (!err && hid_report_reference_matches(profile, data, length)) {
        subscribe_input(conn);
    } else {
        index_now++;
        try_report(conn);
    }
    return BT_GATT_ITER_STOP;
}

static uint8_t discover(struct bt_conn *, const struct bt_gatt_attr *,
                        struct bt_gatt_discover_params *);

static void discover_range(struct bt_conn *conn, enum phase step, uint8_t type, uint16_t start,
                           uint16_t end)
{
    atomic_set(&phase, step);
    discovery = (struct bt_gatt_discover_params){
        .func = discover,
        .type = type,
        .start_handle = start,
        .end_handle = end,
        .uuid = step == SERVICE ? &hid_service.uuid : NULL,
    };
    int err = bt_gatt_discover(conn, &discovery);
    if (err)
        failed(err);
}

/* Some LE gamepads wait for the HID host to enumerate the report map.
 * Read it as a long GATT value but retain no descriptor or input data. */
static uint8_t map_read(struct bt_conn *conn, uint8_t err, struct bt_gatt_read_params *params,
                        const void *data, uint16_t length)
{
    ARG_UNUSED(params);
    if (conn != controller || atomic_get(&phase) != CHARACTERISTICS)
        return BT_GATT_ITER_STOP;
    if (!err && data && length && map_bytes + length <= 2048) {
        map_bytes += length;
        return BT_GATT_ITER_CONTINUE;
    }
    try_report(conn);
    return BT_GATT_ITER_STOP;
}
static void try_report(struct bt_conn *conn)
{
    while (index_now < report_count) {
        struct report *r = &reports[index_now];
        if (r->end > r->value) {
            discover_range(conn, DESCRIPTORS, BT_GATT_DISCOVER_DESCRIPTOR, r->value + 1, r->end);
            return;
        }
        index_now++;
    }
    failed(-ENOENT);
}

static uint8_t discover(struct bt_conn *conn, const struct bt_gatt_attr *attr,
                        struct bt_gatt_discover_params *params)
{
    ARG_UNUSED(params);
    if (conn != controller)
        return BT_GATT_ITER_STOP;
    switch (atomic_get(&phase)) {
    case SERVICE:
        if (!attr) {
            failed(-ENOENT);
            break;
        }
        service_end = ((struct bt_gatt_service_val *)attr->user_data)->end_handle;
        report_count = index_now = 0;
        control_point = report_map = map_bytes = 0;
        discover_range(conn, CHARACTERISTICS, BT_GATT_DISCOVER_CHARACTERISTIC, attr->handle + 1,
                       service_end);
        break;
    case CHARACTERISTICS:
        if (attr) {
            const struct bt_gatt_chrc *ch = attr->user_data;
            if (!bt_uuid_cmp(ch->uuid, BT_UUID_HIDS_REPORT_MAP))
                report_map = ch->value_handle;
            if (!bt_uuid_cmp(ch->uuid, BT_UUID_HIDS_CTRL_POINT))
                control_point = ch->value_handle;
            if (report_count && reports[report_count - 1].end == service_end) {
                reports[report_count - 1].end = attr->handle - 1;
            }
            if (!bt_uuid_cmp(ch->uuid, BT_UUID_HIDS_REPORT) &&
                (ch->properties & BT_GATT_CHRC_NOTIFY) && report_count < ARRAY_SIZE(reports)) {
                reports[report_count++] = (struct report){
                    .value = ch->value_handle,
                    .end = service_end,
                };
            }
            return BT_GATT_ITER_CONTINUE;
        }
        if (profile == CONTROLLER_XBOX && report_map) {
            read_ref = (struct bt_gatt_read_params){
                .func = map_read, .handle_count = 1, .single.handle = report_map};
            if (!bt_gatt_read(conn, &read_ref))
                break;
        }
        try_report(conn);
        break;
    case DESCRIPTORS: {
        struct report *r = &reports[index_now];
        if (attr) {
            if (!bt_uuid_cmp(attr->uuid, BT_UUID_GATT_CCC))
                r->ccc = attr->handle;
            if (!bt_uuid_cmp(attr->uuid, BT_UUID_HIDS_REPORT_REF))
                r->reference = attr->handle;
            return BT_GATT_ITER_CONTINUE;
        }
        if (r->ccc && r->reference) {
            atomic_set(&phase, REFERENCE);
            read_ref = (struct bt_gatt_read_params){
                .func = reference_read,
                .handle_count = 1,
                .single.handle = r->reference,
            };
            int err = bt_gatt_read(conn, &read_ref);
            if (err)
                failed(err);
        } else if (r->ccc && profile == CONTROLLER_DUALSENSE && report_count == 1) {
            subscribe_input(conn);
        } else {
            index_now++;
            try_report(conn);
        }
        break;
    }
    default:
        break;
    }
    return BT_GATT_ITER_STOP;
}

static void security_changed(struct bt_conn *conn, bt_security_t level, enum bt_security_err err)
{
    if (conn != controller || atomic_get(&phase) == CLOSING)
        return;
    printk("HID: Security level=%u error=%u\n", (unsigned)level, (unsigned)err);
    if (err == BT_SECURITY_ERR_PIN_OR_KEY_MISSING && manual && profile == CONTROLLER_XBOX &&
        atomic_get(&phase) == SECURING && !repair_scan &&
        !bt_addr_le_eq(bt_conn_get_dst(conn), BT_ADDR_LE_ANY) &&
        bt_le_bond_exists(BT_ID_DEFAULT, bt_conn_get_dst(conn))) {
        bt_addr_le_copy(&stale_peer, bt_conn_get_dst(conn));
        stale_since = k_uptime_get_32();
        retry = false;
        atomic_set(&repair_pending, 1);
        printk("HID: Xbox key missing. Hold A again within 90 s to renew this bond.\n");
    }
    if (err == BT_SECURITY_ERR_PIN_OR_KEY_MISSING && !manual)
        retry = false;
    if (err || level < BT_SECURITY_L2) {
        failed(err ? err : -EACCES);
    } else if (atomic_get(&phase) == SECURING) {
        discover_range(conn, SERVICE, BT_GATT_DISCOVER_PRIMARY, BT_ATT_FIRST_ATTRIBUTE_HANDLE,
                       BT_ATT_LAST_ATTRIBUTE_HANDLE);
    }
}

static void connected(struct bt_conn *conn, uint8_t err)
{
    if (conn != controller)
        return;
    printk("HID: Connection status=%u\n", err);
    if (err) {
        atomic_set(&pad_error, 256 + err);
        controller = NULL;
        bt_conn_unref(conn);
        idle();
        return;
    }
    if (atomic_get(&phase) != CONNECTING || robot_get_state() == ROBOT_STATE_OTA) {
        bt_conn_disconnect(conn, BT_HCI_ERR_REMOTE_USER_TERM_CONN);
        return;
    }
    robot_set_state(ROBOT_STATE_PAIRING);
    atomic_set(&phase, SECURING);
    int rc = bt_conn_set_security(conn, BT_SECURITY_L2);
    if (rc && rc != -EALREADY && rc != -EBUSY) {
        failed(rc);
    } else if (bt_conn_get_security(conn) >= BT_SECURITY_L2) {
        security_changed(conn, bt_conn_get_security(conn), BT_SECURITY_ERR_SUCCESS);
    }
}

static void disconnected(struct bt_conn *conn, uint8_t reason)
{
    if (conn != controller)
        return;
    if (atomic_get(&phase) != CLOSING)
        atomic_set(&pad_error, 512 + reason);
    printk("HID: Disconnected (%u)\n", reason);
    atomic_set(&phase, CLOSING);
    controller = NULL;
    bt_conn_unref(conn);
    callbacks.disconnected();
    if (robot_is_controller_connected())
        robot_set_state(ROBOT_STATE_IDLE);
    idle();
}

BT_CONN_CB_DEFINE(central_conn_callbacks) = {
    .connected = connected,
    .disconnected = disconnected,
    .security_changed = security_changed,
};

/* Only allow new controller keys in the button-initiated window. */
static enum bt_security_err accept_pairing(struct bt_conn *conn,
                                           const struct bt_conn_pairing_feat *const feat)
{
    ARG_UNUSED(feat);
    return conn == controller && !manual ? BT_SECURITY_ERR_PAIR_NOT_ALLOWED
                                         : BT_SECURITY_ERR_SUCCESS;
}

static const struct bt_conn_auth_cb auth = {.pairing_accept = accept_pairing};

static bool parse_name(struct bt_data *data, void *ctx)
{
    if (data->type == BT_DATA_NAME_COMPLETE || data->type == BT_DATA_NAME_SHORTENED) {
        enum controller_type *type = ctx;
        *type =
            hid_controller_name(data->data, data->data_len, data->type == BT_DATA_NAME_SHORTENED);
        return *type == CONTROLLER_UNKNOWN;
    }
    return true;
}

/* Scan responses can be interleaved with advertisements from other devices. */
static bt_addr_le_t connectable[8];
static size_t next_addr;
static bool seen_connectable(const bt_addr_le_t *addr)
{
    for (size_t i = 0; i < ARRAY_SIZE(connectable); i++) {
        if (bt_addr_le_eq(&connectable[i], addr))
            return true;
    }
    return false;
}

static void connect_pad(const bt_addr_le_t *addr, enum controller_type type)
{
    int err;
    profile = type;
    if (manual) {
        smp_bt_pause_advertising();
        robot_set_state(ROBOT_STATE_PAIRING);
    }
    k_work_reschedule(&timeout_work, K_SECONDS(30));
    if (profile == CONTROLLER_XBOX) {
        /* Request 600 ms supervision for a held command lost to radio failure. */
        err = bt_conn_le_create(addr, BT_CONN_LE_CREATE_CONN, BT_LE_CONN_PARAM(6, 6, 0, 60),
                                &controller);
    } else {
        err =
            bt_conn_le_create(addr, BT_CONN_LE_CREATE_CONN, BT_LE_CONN_PARAM_DEFAULT, &controller);
    }
    if (err) {
        printk("HID: Create failed (%d)\n", err);
        idle();
    }
}

/* Directed or private advertisements may not appear in active scan callbacks.
 * Try one saved Xbox identity per empty scan, rotating through confirmed bonds.
 * A background attempt never triggers fresh pairing or deletes stored keys. */
static bool connect_saved_xbox(void)
{
    static unsigned cursor;
    if (manual || !retry || robot_get_state() != ROBOT_STATE_IDLE)
        return false;
    for (size_t j = 0; j < ARRAY_SIZE(gamepads); j++) {
        struct gamepad *pad = &gamepads[cursor];
        cursor = (cursor + 1) % ARRAY_SIZE(gamepads);
        if (pad->type != CONTROLLER_XBOX || bt_addr_le_eq(&pad->addr, BT_ADDR_LE_ANY) ||
            !bt_le_bond_exists(BT_ID_DEFAULT, &pad->addr))
            continue;
        if (!atomic_cas(&phase, CLOSING, CONNECTING))
            return false;
        printk("HID: Connecting directly to saved Xbox identity\n");
        connect_pad(&pad->addr, CONTROLLER_XBOX);
        return true;
    }
    return false;
}

static void scanned(const bt_addr_le_t *addr, int8_t rssi, uint8_t adv_type,
                    struct net_buf_simple *buf)
{
    ARG_UNUSED(rssi);
    if (atomic_get(&phase) != SCAN || robot_get_state() == ROBOT_STATE_OTA)
        return;
    if (adv_type == BT_GAP_ADV_TYPE_ADV_IND || adv_type == BT_GAP_ADV_TYPE_ADV_DIRECT_IND) {
        ++adv_count;
        bt_addr_le_copy(&connectable[next_addr], addr);
        next_addr = (next_addr + 1) % ARRAY_SIZE(connectable);
    } else if (adv_type != BT_GAP_ADV_TYPE_SCAN_RSP || !seen_connectable(addr)) {
        return;
    }
    if (adv_type == BT_GAP_ADV_TYPE_SCAN_RSP)
        ++response_count;
    enum controller_type type = CONTROLLER_UNKNOWN;
    if (manual) {
        bt_data_parse(buf, parse_name, &type);
        if (manual == DASHBOARD && type != CONTROLLER_XBOX) return;
    } else {
        type = known_profile(addr);
    }
    if (repair_scan && (type != CONTROLLER_XBOX || !bt_addr_le_eq(addr, &stale_peer)))
        return;
    if (type == CONTROLLER_UNKNOWN || !atomic_cas(&phase, SCAN, CONNECTING))
        return;
    printk("HID: Candidate %s RSSI=%d type=%u\n", type == CONTROLLER_XBOX ? "Xbox" : "DualSense",
           rssi, adv_type);
    int err = bt_le_scan_stop();
    if (err) {
        printk("HID: Scan stop failed (%d)\n", err);
        atomic_set(&phase, SCAN);
        return;
    }
    connect_pad(addr, type);
}

static int start_scan(enum scan_origin pairing)
{
    if (robot_get_state() == ROBOT_STATE_OTA || kb_pairing())
        return -EBUSY;
    if (pairing)
        kb_yield_scan();
    if (atomic_get(&phase) != IDLE)
        return -EALREADY;
    if (!hid_reserve(HID_PAD))
        return -EBUSY;
    if (!atomic_cas(&phase, IDLE, SCAN)) {
        hid_release(HID_PAD);
        return -EALREADY;
    }
    manual = pairing;
    repair_scan = false;
    if (pairing == BUTTON && atomic_cas(&repair_pending, 1, 0) &&
        k_uptime_get_32() - stale_since < REPAIR_WINDOW_MS &&
        !bt_addr_le_eq(&stale_peer, BT_ADDR_LE_ANY)) {
        /* Main thread, after disconnect. Zephyr treats NULL/ANY as "all". */
        if (bt_le_bond_exists(BT_ID_DEFAULT, &stale_peer)) {
            int rc = bt_unpair(BT_ID_DEFAULT, &stale_peer);
            if (rc) {
                printk("HID: Cannot remove stale Xbox bond (%d)\n", rc);
                hid_release(HID_PAD);
                atomic_set(&phase, IDLE);
                return rc;
            }
        }
        repair_scan = true;
        printk("HID: Renewing one Xbox bond. Scanning for the same peer.\n");
    }
    retry = true;
    memset(connectable, 0, sizeof(connectable));
    next_addr = 0;
    adv_count = response_count = 0;
    if (pairing) {
        robot_set_state(ROBOT_STATE_PAIRING);
        smp_bt_pause_advertising();
    }
    k_work_reschedule(&timeout_work, pairing ? K_SECONDS(30) : K_SECONDS(8));
    int err = bt_le_scan_start(BT_LE_SCAN_ACTIVE, scanned);
    printk("HID: Scan %s result=%d\n", pairing ? "manual" : "known", err);
    if (err)
        idle();
    return err;
}

static void reconnect(struct k_work *work)
{
    ARG_UNUSED(work);
    if (retry && ble_central_has_bonded_controller() && start_scan(BACKGROUND) == -EBUSY) {
        k_work_reschedule(&reconnect_work, K_SECONDS(5));
    }
}

static void timeout(struct k_work *work)
{
    ARG_UNUSED(work);
    if (atomic_cas(&phase, SCAN, CLOSING)) {
        printk("HID: Timeout, connectable=%u responses=%u\n", adv_count, response_count);
        int stop_err = bt_le_scan_stop();
        if (!stop_err && connect_saved_xbox())
            return;
        idle();
    } else if (atomic_cas(&phase, WAIT_INPUT, CLOSING)) {
        atomic_set(&pad_error, -ETIMEDOUT);
        printk("HID: No input in 160 s after subscription\n");
        if (controller) {
            /* The link encrypted but a pre-privacy bond never completed on the pad.
             * Limit repair to a physically initiated session and this exact peer. */
            if (manual && profile == CONTROLLER_XBOX && !repair_scan &&
                !bt_addr_le_eq(bt_conn_get_dst(controller), BT_ADDR_LE_ANY) &&
                bt_le_bond_exists(BT_ID_DEFAULT, bt_conn_get_dst(controller))) {
                bt_addr_le_copy(&stale_peer, bt_conn_get_dst(controller));
                stale_since = k_uptime_get_32();
                retry = false;
                atomic_set(&repair_pending, 1);
                printk("HID: Incomplete Xbox bond. Hold A within 90 s to renew.\n");
            }
            bt_conn_disconnect(controller, BT_HCI_ERR_REMOTE_USER_TERM_CONN);
        }
    } else if (atomic_get(&phase) != READY && controller) {
        failed(-ETIMEDOUT);
    }
}

int ble_central_init(const struct ble_central_callbacks *cbs)
{
    callbacks = *cbs;
    k_work_init_delayable(&timeout_work, timeout);
    k_work_init_delayable(&reconnect_work, reconnect);
    k_work_init_delayable(&save_work, save_gamepad);
    if (settings_load_one(GAMEPADS_KEY, gamepads, sizeof(gamepads)) != sizeof(gamepads)) {
        memset(gamepads, 0, sizeof(gamepads));
    }
    for (size_t i = 0; i < ARRAY_SIZE(gamepads); i++) {
        if (gamepads[i].type != CONTROLLER_XBOX && gamepads[i].type != CONTROLLER_DUALSENSE) {
            gamepads[i].type = CONTROLLER_UNKNOWN;
        }
    }
    return bt_conn_auth_cb_register(&auth);
}

void ble_prioritize_keyboard(void)
{
    /* Yield the scan immediately on a double tap, never tear down a live pad. */
    if (atomic_cas(&phase, SCAN, CLOSING)) {
        int rc=bt_le_scan_stop();
        if (rc && rc!=-EALREADY) {
            atomic_set(&phase,SCAN);
            return;
        }
        idle();
    }
}

static int manual_scan(enum scan_origin origin)
{
    /* Yield background discovery before an explicit pairing request. */
    k_work_cancel_delayable(&reconnect_work);
    if (!manual && atomic_cas(&phase, SCAN, CLOSING)) {
        retry = false;
        int err = bt_le_scan_stop();
        idle();
        if (err)
            return err;
    }
    return start_scan(origin);
}

int ble_central_start_scan(void)
{
    return manual_scan(BUTTON);
}

int ble_central_scan_xbox(void)
{
    return manual_scan(DASHBOARD);
}

int ble_central_stop_scan(void)
{
    retry = false;
    k_work_cancel_delayable(&reconnect_work);
    if (!atomic_cas(&phase, SCAN, CLOSING)) {
        return controller ? close_link() : 0;
    }
    int err = bt_le_scan_stop();
    idle();
    return err;
}

int ble_central_disconnect(void)
{
    retry = false;
    return close_link();
}

bool ble_central_is_xbox(void) { return profile == CONTROLLER_XBOX; }
bool ble_central_is_connected(void) { return atomic_get(&phase) == READY; }

int ble_central_start_reconnect(void)
{
    if (!ble_central_has_bonded_controller())
        return -ENOENT;
    retry = true;
    k_work_reschedule(&reconnect_work, K_MSEC(100));
    return 0;
}

/* Explicit two-button gesture in idle. Do not remove NUS or unrelated keys. */
int ble_central_forget_gamepads(void)
{
    if (robot_get_state() != ROBOT_STATE_IDLE)
        return -EBUSY;
    if (atomic_get(&phase) == SCAN && !manual) {
        int err = ble_central_stop_scan();
        if (err)
            return err;
    }
    if (!atomic_cas(&phase, IDLE, CLOSING))
        return -EBUSY;
    retry = false;
    k_work_cancel_delayable(&reconnect_work);
    atomic_set(&repair_pending, 0);
    struct k_work_sync sync;
    k_work_cancel_delayable_sync(&save_work, &sync);
    int result = 0;
    for (size_t i = 0; i < ARRAY_SIZE(gamepads); i++) {
        if (!gamepads[i].type)
            continue;
        if (bt_le_bond_exists(BT_ID_DEFAULT, &gamepads[i].addr)) {
            int err = bt_unpair(BT_ID_DEFAULT, &gamepads[i].addr);
            if (err) {
                result = err;
                continue;
            }
        }
        gamepads[i] = (struct gamepad){0};
    }
    int err = settings_save_one(GAMEPADS_KEY, gamepads, sizeof(gamepads));
    idle();
    return result ? result : err;
}
