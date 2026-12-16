/* SPDX-License-Identifier: Apache-2.0
 * A distinct peer initiates display-to-keyboard authentication. This fixture
 * drives the actual GATT callbacks, with either boot or numbered reports. */
static void kb_emit(int h, int uuid, void *data)
{
    struct bt_gatt_attr a = {h, uuid, data};
    assert(!h || (h >= kd.start_handle && h <= kd.end_handle));
    kd.func(&cherry, h ? &a : NULL, &kd);
}
static void kb_fixture(bool boot)
{
    int peer = 4;
    struct net_buf_simple none = {0};
    struct net_buf_simple named = {
        {BT_DATA_NAME_COMPLETE, (uint8_t *)"CHERRY KW 7100 MINI BT", 22}};
    assert(kb_status() == KB_SEARCH);
    kb_seen(&peer, -40, BT_GAP_ADV_TYPE_ADV_IND, &none);
    kb_seen(&peer, -40, BT_GAP_ADV_TYPE_SCAN_RSP, &named);
    assert(kb_conn == &cherry && kb_status() == KB_CONNECT);
    kb_connected(&cherry, 0);
    if (kb_manual) {
        assert(kb_accept(&cherry, NULL) == BT_SECURITY_ERR_SUCCESS);
        kb_passkey(&cherry, 123);
        assert(kb_display_code() == 123);
        bonded[peer] = true;
    } else
        assert(kb_accept(&cherry, NULL) == BT_SECURITY_ERR_PAIR_NOT_ALLOWED);
    kb_secured(&cherry, 3, BT_SECURITY_ERR_SUCCESS);
    assert(kb_display_code() == -1);
    kb_emit(33, 0, &(struct bt_gatt_service_val){63});
    kb_emit(34, 0, &(struct bt_gatt_chrc){BT_UUID_HIDS_REPORT_MAP, 2, 35});
    kb_emit(36, 0, &(struct bt_gatt_chrc){BT_UUID_HIDS_PROTOCOL_MODE, 4, 37});
    kb_emit(38, 0,
            &(struct bt_gatt_chrc){boot ? BT_UUID_HIDS_BOOT_KB_IN_REPORT : BT_UUID_HIDS_REPORT, 16,
                                   39});
    if (!boot)
        kb_emit(42, 0, &(struct bt_gatt_chrc){BT_UUID_HIDS_BOOT_KB_IN_REPORT, 16, 43});
    kb_emit(44, 0, &(struct bt_gatt_chrc){BT_UUID_HIDS_CTRL_POINT, 4, 45});
    kb_emit(0, 0, NULL);
    if (boot) {
        assert(kr.single.handle == 35);
        kr.func(&cherry, 0, &kr, (uint8_t[]){5}, 1);
        kr.func(&cherry, 0, &kr, NULL, 0);
    } else {
        static const uint8_t map[] = {5,    1, 9,    6, 0xa1, 1, 0x85, 7, 5,    7,
                                      0x75, 1, 0x95, 8, 0x81, 2, 0x75, 8, 0x95, 1,
                                      0x81, 1, 0x75, 8, 0x95, 6, 0x81, 0, 0xc0};
        assert(kr.single.handle == 35);
        kr.func(&cherry, 0, &kr, map, 11);
        kr.func(&cherry, 0, &kr, map + 11, sizeof(map) - 11);
        kr.func(&cherry, 0, &kr, NULL, 0);
    }
    kb_emit(40, BT_UUID_GATT_CCC, NULL);
    if (!boot)
        kb_emit(41, BT_UUID_HIDS_REPORT_REF, NULL);
    kb_emit(0, 0, NULL);
    if (!boot) {
        assert(kr.single.handle == 41);
        kr.func(&cherry, 0, &kr, (uint8_t[]){7, 1}, 2);
    }
    assert(ks.value_handle == 39 && ks.ccc_handle == 40 && ks.min_security == 3);
    ks.subscribe(&cherry, 0, &ks);
    assert(kb_status() == KB_READY);
    kb_tick();
}
static void kb_key(uint8_t key)
{
    uint8_t report[8] = {0, 0, key};
    assert(ks.notify(&cherry, &ks, report, sizeof(report)) == BT_GATT_ITER_CONTINUE);
}
