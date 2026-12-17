/* SPDX-License-Identifier: Apache-2.0 */
#pragma once
typedef int bt_addr_le_t;
#define BT_ADDR_LE_ANY (&(const bt_addr_le_t){0})
typedef int bt_security_t;
enum bt_security_err {
    BT_SECURITY_ERR_SUCCESS,
    BT_SECURITY_ERR_PIN_OR_KEY_MISSING = 2,
    BT_SECURITY_ERR_PAIR_NOT_ALLOWED = 6
};
enum {
    BT_SECURITY_L2 = 2,
    BT_SECURITY_L3 = 3,
    BT_UUID_HIDS_CTRL_POINT = 0x2a4c,
    BT_UUID_HIDS_REPORT_MAP = 0x2a4b,
    BT_UUID_HIDS_PROTOCOL_MODE = 0x2a4e,
    BT_UUID_HIDS_BOOT_KB_IN_REPORT = 0x2a22,
    BT_GATT_ITER_STOP = 0,
    BT_GATT_ITER_CONTINUE,
    BT_GATT_DISCOVER_PRIMARY,
    BT_GATT_DISCOVER_CHARACTERISTIC,
    BT_GATT_DISCOVER_DESCRIPTOR,
    BT_DATA_NAME_COMPLETE,
    BT_DATA_NAME_SHORTENED,
    BT_GAP_ADV_TYPE_ADV_IND,
    BT_GAP_ADV_TYPE_ADV_DIRECT_IND,
    BT_GAP_ADV_TYPE_SCAN_RSP,
    BT_ATT_FIRST_ATTRIBUTE_HANDLE = 1,
    BT_ATT_LAST_ATTRIBUTE_HANDLE = 65535,
    BT_UUID_HIDS_VAL = 0x1812,
    BT_UUID_HIDS_REPORT = 0x2a4d,
    BT_UUID_GATT_CCC = 0x2902,
    BT_UUID_HIDS_REPORT_REF = 0x2908,
    BT_GATT_SUBSCRIBE_FLAG_VOLATILE = 0,
    BT_GATT_CCC_NOTIFY = 1,
    BT_GATT_CHRC_NOTIFY = 0x10
};
struct bt_uuid_16 {
    int uuid;
};
#define BT_UUID_INIT_16(v) {v}
#define bt_uuid_cmp(a, b) ((a) != (b))
struct bt_conn {
    int addr;
};
struct bt_conn_pairing_feat {
    int x;
};
struct bt_conn_auth_cb {
    void (*passkey_display)(struct bt_conn *, unsigned int);
    void (*cancel)(struct bt_conn *);
    enum bt_security_err (*pairing_accept)(struct bt_conn *, const struct bt_conn_pairing_feat *);
};
struct conn_cb {
    void (*connected)(struct bt_conn *, uint8_t);
    void (*disconnected)(struct bt_conn *, uint8_t);
    void (*security_changed)(struct bt_conn *, bt_security_t, enum bt_security_err);
};
#define BT_CONN_CB_DEFINE(n) struct conn_cb n
struct bt_gatt_attr {
    uint16_t handle;
    int uuid;
    void *user_data;
};
struct bt_gatt_service_val {
    uint16_t end_handle;
};
struct bt_gatt_chrc {
    int uuid, properties;
    uint16_t value_handle;
};
struct bt_gatt_discover_params {
    uint8_t (*func)(struct bt_conn *, const struct bt_gatt_attr *,
                    struct bt_gatt_discover_params *);
    uint8_t type;
    uint16_t start_handle, end_handle;
    const int *uuid;
};
struct bt_gatt_read_params {
    uint8_t (*func)(struct bt_conn *, uint8_t, struct bt_gatt_read_params *, const void *,
                    uint16_t);
    int handle_count;
    struct {
        uint16_t handle;
    } single;
};
struct bt_gatt_subscribe_params {
    uint8_t (*notify)(struct bt_conn *, struct bt_gatt_subscribe_params *, const void *, uint16_t);
    void (*subscribe)(struct bt_conn *, uint8_t, struct bt_gatt_subscribe_params *);
    int min_security, value_handle, ccc_handle, value, flags[1];
};
struct bt_data {
    int type;
    uint8_t *data;
    size_t data_len;
};
struct net_buf_simple {
    struct bt_data name;
};
