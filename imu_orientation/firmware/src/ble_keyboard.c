/* SPDX-License-Identifier: Apache-2.0
 * Dedicated, authenticated CHERRY HOGP link. Only the BLE initiator is shared
 * with the gamepad. No GATT handles, security callbacks or key state are shared. */
#include "ble_keyboard.h"
#include "robot_state.h"
#include <zephyr/kernel.h>
#include <zephyr/bluetooth/bluetooth.h>
#include <zephyr/bluetooth/conn.h>
#include <zephyr/bluetooth/gatt.h>
#include <zephyr/settings/settings.h>
#include <string.h>

#define KB_KEY "proxi/cherry1"
static struct bt_conn *kb_conn;
static bt_addr_le_t kb_addr;
static atomic_t kb_phase, kb_last_error, kb_code, kb_stop, kb_save;
/* Diagnostics count packets, never keys or passkeys. Per connection. */
static atomic_t kb_packets, kb_invalid, kb_length, kb_neutral;
static bool kb_manual, kb_known;
static uint32_t kb_due, kb_retry;
static void (*kb_action)(int);
static struct kb_keys keys;
static struct bt_gatt_discover_params kd;
static struct bt_gatt_read_params kr;
static struct bt_gatt_subscribe_params ks;
static const struct bt_uuid_16 kservice = BT_UUID_INIT_16(BT_UUID_HIDS_VAL);
struct kb_characteristic {
    uint16_t value, end, ccc, reference;
    bool boot;
};
static struct kb_characteristic inputs[8];
static unsigned ninputs, cur;
static uint16_t kend, mode_handle, map_handle, kb_control;
static uint8_t layout[768], input_id;
static size_t map_size;
static bool id_valid;
static bt_addr_le_t possible[8];
static unsigned cursor;
static bool valid_addr(const bt_addr_le_t *addr) { return !bt_addr_le_eq(addr, BT_ADDR_LE_ANY); }
int kb_status(void) { return atomic_get(&kb_phase); }
unsigned kb_reports(void) { return (unsigned)atomic_get(&kb_packets); }
unsigned kb_rejected(void) { return (unsigned)atomic_get(&kb_invalid); }
static atomic_t kb_reset;
void kb_require_neutral(void)
{
    atomic_set(&kb_neutral, 0);
    atomic_set(&kb_reset, 1);
}
bool kb_activated(void) { return atomic_get(&kb_neutral) != 0; }
int kb_error(void) { return atomic_get(&kb_last_error); }
int kb_display_code(void) { return atomic_get(&kb_code) - 1; }
bool kb_saved(void)
{
    return kb_known && valid_addr(&kb_addr) && bt_le_bond_exists(BT_ID_DEFAULT, &kb_addr);
}
bool kb_pairing(void) { return kb_manual && kb_status() != KB_IDLE && kb_status() != KB_READY; }
bool kb_block_motion(void) { return atomic_get(&kb_stop) || kb_pairing(); }

static void kb_idle(void)
{
    hid_release(HID_KEYBOARD);
    kb_manual = false;
    atomic_set(&kb_code, 0);
    atomic_set(&kb_stop, 0);
    keys = (struct kb_keys){0};
    atomic_set(&kb_neutral, 0);
    kb_retry = k_uptime_get_32() + 3000U;
    atomic_set(&kb_phase, KB_IDLE);
}
static void kb_fail(int err)
{
    atomic_set(&kb_last_error, err);
    atomic_set(&kb_code, 0);
    if (kb_status() == KB_SEARCH)
        bt_le_scan_stop();
    if (kb_conn) {
        if (atomic_set(&kb_phase, KB_CLOSING) != KB_CLOSING)
            bt_conn_disconnect(kb_conn, BT_HCI_ERR_REMOTE_USER_TERM_CONN);
    } else
        kb_idle();
}
void kb_yield_scan(void)
{
    if (!kb_manual && atomic_cas(&kb_phase, KB_SEARCH, KB_CLOSING)) {
        bt_le_scan_stop();
        kb_idle();
    }
}
void kb_cancel(void)
{
    if (kb_pairing())
        kb_fail(-ECANCELED);
}
int kb_pair(void)
{
    if (robot_get_state() == ROBOT_STATE_OTA)
        return -EBUSY;
    kb_yield_scan();
    if (!atomic_cas(&kb_phase, KB_IDLE, KB_QUEUED))
        return -EBUSY;
    kb_manual = true;
    kb_due = k_uptime_get_32() + 40000u;
    atomic_set(&kb_last_error, 0);
    return 0;
}
static void kb_passkey(struct bt_conn *c, unsigned int passkey)
{
    if (c == kb_conn && kb_manual && passkey <= 999999 && kb_status() == KB_AUTH)
        atomic_set(&kb_code, (int)passkey + 1);
}
static void kb_hide(struct bt_conn *c)
{
    if (c == kb_conn)
        atomic_set(&kb_code, 0);
}
static enum bt_security_err kb_accept(struct bt_conn *c, const struct bt_conn_pairing_feat *feat)
{
    ARG_UNUSED(feat);
    return c == kb_conn && kb_manual && kb_status() == KB_AUTH ? BT_SECURITY_ERR_SUCCESS
                                                               : BT_SECURITY_ERR_PAIR_NOT_ALLOWED;
}
static const struct bt_conn_auth_cb kb_auth = {
    .pairing_accept = kb_accept,
    .passkey_display = kb_passkey,
    .cancel = kb_hide,
};
static uint8_t kb_notify(struct bt_conn *c, struct bt_gatt_subscribe_params *p, const void *data,
                         uint16_t len)
{
    ARG_UNUSED(p);
    if (c != kb_conn || kb_status() == KB_CLOSING)
        return BT_GATT_ITER_STOP;
    if (!data) {
        if (kb_action)
            kb_action(KB_LOST);
        kb_fail(-ENOTCONN);
        return BT_GATT_ITER_STOP;
    }
    if (kb_status() != KB_READY || robot_get_state() == ROBOT_STATE_OTA)
        return BT_GATT_ITER_CONTINUE;
    /* Only the HID receive path mutates the decoder. A held key cannot
     * cause motion when an upload is aborted. */
    if (atomic_set(&kb_reset, 0))
        keys = (struct kb_keys){0};
    int a = kb_decode(&keys, data, len, input_id);
    atomic_set(&kb_length, len);
    if (a < 0)
        atomic_inc(&kb_invalid);
    else {
        atomic_inc(&kb_packets);
        if (keys.released)
            atomic_set(&kb_neutral, 1);
    }
    if (a < 0 && keys.driving) {
        keys.driving = false;
        keys.released = false;
        if (kb_action)
            kb_action(KB_RELEASE);
    }
    if (a >= 0) {
        atomic_set(&kb_stop, !!(keys.held & KB_STOP));
        if (a && kb_action)
            kb_action(a);
    }
    return BT_GATT_ITER_CONTINUE;
}
static void kb_subscribed(struct bt_conn *c, uint8_t err, struct bt_gatt_subscribe_params *p)
{
    ARG_UNUSED(p);
    if (c != kb_conn || kb_status() != KB_LISTEN)
        return;
    if (err) {
        kb_fail(err);
        return;
    }
    keys = (struct kb_keys){0};
    /* A fresh neutral report is required before accepting any movement. */
    keys.released = false;
    atomic_set(&kb_neutral, 0);
    atomic_set(&kb_packets, 0);
    atomic_set(&kb_invalid, 0);
    atomic_set(&kb_length, 0);
    if (kb_manual) {
        bt_addr_le_copy(&kb_addr, bt_conn_get_dst(c));
        kb_known = true;
        atomic_set(&kb_save, 1);
    }
    atomic_set(&kb_last_error, 0);
    atomic_set(&kb_phase, KB_READY);
    if (kb_control) {
        uint8_t awake = 1; /* HID Control Point: Exit Suspend. */
        (void)bt_gatt_write_without_response(c, kb_control, &awake, 1, false);
    }
    kb_manual = false;
    hid_release(HID_KEYBOARD);
}
static void kb_subscribe(void)
{
    struct kb_characteristic *r = &inputs[cur];
    uint8_t protocol = r->boot ? 0 : 1;
    if (mode_handle &&
        bt_gatt_write_without_response(kb_conn, mode_handle, &protocol, 1, false)) {
        kb_fail(-EIO);
        return;
    }
    if (r->boot)
        input_id = 0;
    ks = (struct bt_gatt_subscribe_params){.value_handle = r->value,
                                           .ccc_handle = r->ccc,
                                           .notify = kb_notify,
                                           .subscribe = kb_subscribed,
                                           .value = BT_GATT_CCC_NOTIFY,
                                           .min_security = BT_SECURITY_L3};
    atomic_set_bit(ks.flags, BT_GATT_SUBSCRIBE_FLAG_VOLATILE);
    atomic_set(&kb_phase, KB_LISTEN);
    int rc = bt_gatt_subscribe(kb_conn, &ks);
    if (rc)
        kb_fail(rc);
}
static uint8_t kb_find(struct bt_conn *, const struct bt_gatt_attr *,
                       struct bt_gatt_discover_params *);
static void kb_range(uint8_t kind, uint16_t first, uint16_t last)
{
    kd = (struct bt_gatt_discover_params){.func = kb_find,
                                          .type = kind,
                                          .start_handle = first,
                                          .end_handle = last,
                                          .uuid = kind == BT_GATT_DISCOVER_PRIMARY ? &kservice.uuid
                                                                                   : NULL};
    int rc = bt_gatt_discover(kb_conn, &kd);
    if (rc)
        kb_fail(rc);
}
static void kb_next(void)
{
    /* Match both the report ID and input type, even if a boot
     * characteristic comes first. Fall back only after all references. */
    for (;;) {
        while (cur < ninputs) {
            struct kb_characteristic *r = &inputs[cur];
            if (r->end > r->value && (r->boot ? !id_valid && mode_handle : id_valid)) {
                kb_range(BT_GATT_DISCOVER_DESCRIPTOR, r->value + 1, r->end);
                return;
            }
            cur++;
        }
        if (!id_valid || !mode_handle)
            break;
        id_valid = false;
        cur = 0;
    }
    kb_fail(-ENOENT);
}
static uint8_t kb_read_complete(struct bt_conn *c, uint8_t err, struct bt_gatt_read_params *p,
                                const void *data, uint16_t n)
{
    if (c != kb_conn || kb_status() != KB_DISCOVER)
        return BT_GATT_ITER_STOP;
    if (p->single.handle == map_handle) {
        if (!err && data && n) {
            if (n > sizeof(layout) - map_size) {
                kb_next(); /* Oversized descriptor, try Boot only. */
                return BT_GATT_ITER_STOP;
            }
            memcpy(layout + map_size, data, n);
            map_size += n;
            return BT_GATT_ITER_CONTINUE;
        }
        id_valid = !err && kb_report_id(layout, map_size, &input_id);
        kb_next();
    } else {
        const uint8_t *ref = data;
        if (!err && ref && n == 2 && ref[1] == 1 && ref[0] == input_id)
            kb_subscribe();
        else {
            cur++;
            kb_next();
        }
    }
    return BT_GATT_ITER_STOP;
}
static void kb_read(uint16_t h)
{
    kr = (struct bt_gatt_read_params){
        .func = kb_read_complete, .handle_count = 1, .single.handle = h};
    int rc = bt_gatt_read(kb_conn, &kr);
    if (rc)
        kb_fail(rc);
}
static uint8_t kb_find(struct bt_conn *c, const struct bt_gatt_attr *a,
                       struct bt_gatt_discover_params *p)
{
    if (c != kb_conn || kb_status() != KB_DISCOVER)
        return BT_GATT_ITER_STOP;
    if (p->type == BT_GATT_DISCOVER_PRIMARY) {
        if (!a) {
            kb_fail(-ENOENT);
            return BT_GATT_ITER_STOP;
        }
        kend = ((struct bt_gatt_service_val *)a->user_data)->end_handle;
        kb_range(BT_GATT_DISCOVER_CHARACTERISTIC, a->handle + 1, kend);
    } else if (p->type == BT_GATT_DISCOVER_CHARACTERISTIC) {
        if (a) {
            const struct bt_gatt_chrc *ch = a->user_data;
            if (ninputs && inputs[ninputs - 1].end == kend)
                inputs[ninputs - 1].end = a->handle - 1;
            bool boot = !bt_uuid_cmp(ch->uuid, BT_UUID_HIDS_BOOT_KB_IN_REPORT);
            if (!bt_uuid_cmp(ch->uuid, BT_UUID_HIDS_CTRL_POINT))
                kb_control = ch->value_handle;
            if (!bt_uuid_cmp(ch->uuid, BT_UUID_HIDS_PROTOCOL_MODE))
                mode_handle = ch->value_handle;
            if (!bt_uuid_cmp(ch->uuid, BT_UUID_HIDS_REPORT_MAP))
                map_handle = ch->value_handle;
            if ((boot || !bt_uuid_cmp(ch->uuid, BT_UUID_HIDS_REPORT)) &&
                (ch->properties & BT_GATT_CHRC_NOTIFY) && ninputs < ARRAY_SIZE(inputs))
                inputs[ninputs++] = (struct kb_characteristic){
                    .value = ch->value_handle, .end = kend, .boot = boot};
            return BT_GATT_ITER_CONTINUE;
        }
        if (map_handle)
            kb_read(map_handle);
        else
            kb_next();
    } else if (cur < ninputs) {
        struct kb_characteristic *r = &inputs[cur];
        if (a) {
            if (!bt_uuid_cmp(a->uuid, BT_UUID_GATT_CCC))
                r->ccc = a->handle;
            if (!bt_uuid_cmp(a->uuid, BT_UUID_HIDS_REPORT_REF))
                r->reference = a->handle;
            return BT_GATT_ITER_CONTINUE;
        }
        if (r->ccc && r->boot)
            kb_subscribe();
        else if (r->ccc && r->reference)
            kb_read(r->reference);
        else {
            cur++;
            kb_next();
        }
    }
    return BT_GATT_ITER_STOP;
}
static void kb_secured(struct bt_conn *c, bt_security_t level, enum bt_security_err err)
{
    if (c != kb_conn || kb_status() != KB_AUTH)
        return;
    kb_hide(c);
    if (err || level < BT_SECURITY_L3) {
        kb_fail(err ? (int)err : -EACCES);
        return;
    }
    if (!atomic_cas(&kb_phase, KB_AUTH, KB_DISCOVER))
        return;
    kb_due = k_uptime_get_32() + 15000;
    ninputs = cur = kb_control = mode_handle = map_handle = map_size = input_id = 0;
    id_valid = false;
    kb_range(BT_GATT_DISCOVER_PRIMARY, BT_ATT_FIRST_ATTRIBUTE_HANDLE, BT_ATT_LAST_ATTRIBUTE_HANDLE);
}
static void kb_connected(struct bt_conn *c, uint8_t err)
{
    if (c != kb_conn)
        return;
    if (err) {
        bt_conn_unref(c);
        kb_conn = NULL;
        kb_fail(err);
        return;
    }
    if (kb_status() != KB_CONNECT || robot_get_state() == ROBOT_STATE_OTA) {
        kb_fail(-ECANCELED);
        return;
    }
    atomic_set(&kb_phase, KB_AUTH);
    kb_due = k_uptime_get_32() + 35000;
    int rc = bt_conn_auth_cb_overlay(c, &kb_auth);
    if (rc) {
        kb_fail(rc);
        return;
    }
    rc = bt_conn_set_security(c, BT_SECURITY_L3);
    if (rc && rc != -EALREADY && rc != -EBUSY)
        kb_fail(rc);
    else if (bt_conn_get_security(c) >= BT_SECURITY_L3)
        kb_secured(c, bt_conn_get_security(c), BT_SECURITY_ERR_SUCCESS);
}
static void kb_disconnected(struct bt_conn *c, uint8_t reason)
{
    if (c != kb_conn)
        return;
    if (kb_status() != KB_CLOSING)
        atomic_set(&kb_last_error, reason);
    if (kb_action)
        kb_action(KB_LOST);
    kb_conn = NULL;
    bt_conn_unref(c);
    kb_idle();
}
BT_CONN_CB_DEFINE(kb_callbacks) = {
    .connected = kb_connected, .disconnected = kb_disconnected, .security_changed = kb_secured};

static bool kb_name(struct bt_data *d, void *found)
{
    if ((d->type == BT_DATA_NAME_COMPLETE || d->type == BT_DATA_NAME_SHORTENED) &&
        kb_match_name(d->data, d->data_len, d->type == BT_DATA_NAME_SHORTENED)) {
        *(bool *)found = true;
        return false;
    }
    return true;
}
static void kb_seen(const bt_addr_le_t *addr, int8_t rssi, uint8_t type, struct net_buf_simple *b)
{
    ARG_UNUSED(rssi);
    if (kb_status() != KB_SEARCH || robot_get_state() == ROBOT_STATE_OTA || !valid_addr(addr))
        return;
    if (type == BT_GAP_ADV_TYPE_ADV_IND || type == BT_GAP_ADV_TYPE_ADV_DIRECT_IND) {
        bt_addr_le_copy(&possible[cursor++ % ARRAY_SIZE(possible)], addr);
    } else if (type == BT_GAP_ADV_TYPE_SCAN_RSP) {
        bool seen = false;
        for (size_t i = 0; i < ARRAY_SIZE(possible); i++)
            seen |= bt_addr_le_eq(&possible[i], addr);
        if (!seen)
            return;
    } else
        return;
    bool found = false;
    if (kb_manual)
        bt_data_parse(b, kb_name, &found);
    else
        found = kb_saved() && bt_addr_le_eq(&kb_addr, addr);
    if (!found || !atomic_cas(&kb_phase, KB_SEARCH, KB_CONNECT))
        return;
    if (bt_le_scan_stop()) {
        atomic_set(&kb_phase, KB_SEARCH);
        return;
    }
    kb_due = k_uptime_get_32() + 10000;
    /* Request 600 ms link supervision so sudden radio loss is detected
     * promptly even when the keyboard sends no reports for a held key. */
    int rc =
        bt_conn_le_create(addr, BT_CONN_LE_CREATE_CONN, BT_LE_CONN_PARAM(24, 24, 0, 60), &kb_conn);
    if (rc)
        kb_fail(rc);
}
void kb_init(void (*action)(int))
{
    kb_action = action;
    kb_known = settings_load_one(KB_KEY, &kb_addr, sizeof(kb_addr)) == sizeof(kb_addr) &&
               valid_addr(&kb_addr);
    kb_retry = k_uptime_get_32() + 9000;
}
void kb_tick(void)
{
    uint32_t now = k_uptime_get_32();
    if (atomic_cas(&kb_save, 1, 0) && kb_saved()) {
        int rc = settings_save_one(KB_KEY, &kb_addr, sizeof(kb_addr));
        if (rc)
            atomic_set(&kb_last_error, rc);
    }
    int s = kb_status();
    if (s == KB_READY || s == KB_CLOSING)
        return;
    if (robot_get_state() == ROBOT_STATE_OTA) {
        if (s != KB_IDLE)
            kb_fail(-ECANCELED);
        return;
    }
    if (s == KB_IDLE) {
        if ((int32_t)(now - kb_retry) < 0 || !kb_saved())
            return;
        if (!atomic_cas(&kb_phase, KB_IDLE, KB_QUEUED))
            return;
        kb_due = now + 12000;
        s = KB_QUEUED;
    }
    if ((int32_t)(now - kb_due) >= 0) {
        kb_fail(-ETIMEDOUT);
        return;
    }
    if (s != KB_QUEUED || !hid_reserve(HID_KEYBOARD))
        return;
    memset(possible, 0, sizeof(possible));
    cursor = 0;
    kb_due = now + (kb_manual ? 30000 : 4000);
    atomic_set(&kb_phase, KB_SEARCH);
    int rc = bt_le_scan_start(BT_LE_SCAN_ACTIVE, kb_seen);
    if (rc)
        kb_fail(rc);
}
