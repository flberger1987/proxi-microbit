/* SPDX-License-Identifier: Apache-2.0 */
/* Callback replay for the actual central. The radio, scheduler, and persistent
 * storage are fakes. A separate target build checks the Zephyr ABI. */
#include <assert.h>
#include <errno.h>
#include <stdio.h>
#include <string.h>
#include "ble_central.h"

#define CONFIG_BT_MAX_PAIRED 4
static uint32_t clock_ms;
#define k_uptime_get_32() clock_ms
#define ARRAY_SIZE(x) (sizeof(x) / sizeof((x)[0]))
#define ARG_UNUSED(x) ((void)(x))
#define printk(...) ((void)printf(__VA_ARGS__))
typedef int atomic_t;
static int atomic_set(int *x, int y)
{
    int old = *x;
    *x = y;
    return old;
}
#define atomic_get(x) (*(x))
#define atomic_set_bit(x, b) (*(x) |= 1 << (b))
#define atomic_cas(x, a, b) (*(x) == (a) && (atomic_set(x, b), true))
struct k_work {
    int unused;
};
struct k_work_delayable {
    void (*fn)(struct k_work *);
    bool pending;
};
struct k_work_sync {
    int x;
};
#define k_work_init_delayable(w, f) ((w)->fn = f)
#define k_work_reschedule(w, t) ((w)->pending = true)
#define k_work_cancel_delayable(w) ((w)->pending = false)
#define k_work_cancel_delayable_sync(w, s) ((void)(s), (w)->pending = false)
#define atomic_inc(x) ((*(x))++)
static unsigned char keyboard_store[16];
static size_t kb_len;
static unsigned char store[128];
static size_t saved_size;
static int settings_load_one(const char *key, void *data, size_t size)
{
    if (!strcmp(key, "proxi/cherry1")) {
        assert(size >= kb_len);
        memcpy(data, keyboard_store, kb_len);
        return kb_len;
    }
    assert(!strcmp(key, "proxi/gamepads1") && saved_size <= size);
    memcpy(data, store, saved_size);
    return (int)saved_size;
}
static int settings_save_one(const char *key, const void *data, size_t size)
{
    if (!strcmp(key, "proxi/cherry1")) {
        assert(size <= sizeof(keyboard_store));
        memcpy(keyboard_store, data, size);
        kb_len = size;
        return 0;
    }
    assert(!strcmp(key, "proxi/gamepads1") && size <= sizeof(store));
    memcpy(store, data, size);
    saved_size = size;
    return 0;
}
static bool paused;
void smp_bt_pause_advertising(void) { paused = true; }
void smp_bt_resume_advertising(void) { paused = false; }
static enum robot_state state;
void robot_set_state(enum robot_state s) { state = s; }
enum robot_state robot_get_state(void) { return state; }
bool robot_is_controller_connected(void) { return state == ROBOT_STATE_CONNECTED; }

#include "virtual/radio_fake.h"
#include "ble_keyboard.c"
#include "ble_central.c"

#include "virtual/keyboard_fixture.h"
static int commands[513];
static void action(int a)
{
    assert(a > 0 && a <= KB_LOST);
    commands[a]++;
}
static int ready_count, received;
static void ready(void) { ++ready_count; }
static void lost(void) {}
static void input(const struct xbox_input *value)
{
    assert(value->buttons == 0);
    ++received;
}
static void emit(uint16_t h, int uuid, void *data)
{
    struct bt_gatt_attr attr = {h, uuid, data};
    assert(!h || (h >= discovery.start_handle && h <= discovery.end_handle));
    discovery.func(&pad, h ? &attr : NULL, &discovery);
}

int main(void)
{
    const struct ble_central_callbacks cbs = {.connected=ready, .disconnected=lost, .input_received=input};
    const char digits[] = "001177";
    assert(KB_ROUND_MS == 13600);
    for (unsigned round = 0; round < 3; round++) {
        for (unsigned j = 0; j < 6; j++) {
            unsigned start = round * 13600 + j * 1900;
            assert(kb_digit_at(1177, start) == digits[j]);
            assert(kb_digit_at(1177, start + 1599) == digits[j]);
            assert(kb_digit_at(1177, start + 1600) == ' ');
            assert(kb_digit_at(1177, start + 1899) == ' ');
        }
        assert(kb_digit_at(1177, round * 13600 + 13599) == ' ');
    }
    assert(kb_digit_at(0, 9500) == '0' && kb_digit_at(999999, 9500) == '9');
    assert(kb_digit_at(1000000, 0) == ' ');
    assert(!ble_central_init(&cbs));
    kb_init(action);
    int a = 1, b = 2;
    bonded[9] = true;
    struct net_buf_simple empty = {0};
    struct net_buf_simple xbox = {
        {BT_DATA_NAME_COMPLETE, (uint8_t *)"Xbox Wireless Controller", 24}};
    assert(!ble_central_has_bonded_controller());
    assert(!ble_central_start_scan() && paused);
    scanned(&a, 0, BT_GAP_ADV_TYPE_ADV_IND, &empty);
    scanned(&b, 0, BT_GAP_ADV_TYPE_ADV_IND, &empty);
    scanned(&a, 0, BT_GAP_ADV_TYPE_SCAN_RSP, &xbox);
    assert(controller == &pad && pad.addr == a);
    connected(&dashboard, 1);
    assert(controller == &pad && !releases);
    connected(&pad, 0);
    assert(phase == SECURING);
    bonded[a] = true;
    security_changed(&pad, 2, 0);
    emit(10, 0, &(struct bt_gatt_service_val){30});
    emit(11, 0, &(struct bt_gatt_chrc){BT_UUID_HIDS_REPORT, 16, 12});
    emit(15, 0, &(struct bt_gatt_chrc){0x2a4b, 0, 16});
    emit(18, 0, &(struct bt_gatt_chrc){BT_UUID_HIDS_REPORT, 16, 19});
    emit(0, 0, NULL);
    assert(read_ref.single.handle == 16);
    assert(read_ref.func(&pad, 0, &read_ref, (uint8_t[]){5, 1}, 2) == BT_GATT_ITER_CONTINUE);
    read_ref.func(&pad, 0, &read_ref, NULL, 0);
    assert(discovery.start_handle == 13 && discovery.end_handle == 14);
    emit(13, BT_UUID_GATT_CCC, NULL);
    emit(14, BT_UUID_HIDS_REPORT_REF, NULL);
    emit(0, 0, NULL);
    assert(read_ref.single.handle == 14);
    read_ref.func(&pad, 0, &read_ref, (uint8_t[]){2, 1}, 2);
    assert(discovery.start_handle == 20 && !ready_count);
    emit(20, BT_UUID_HIDS_REPORT_REF, NULL);
    emit(21, BT_UUID_GATT_CCC, NULL);
    emit(0, 0, NULL);
    read_ref.func(&pad, 0, &read_ref, (uint8_t[]){1, 1}, 2);
    assert(subscription.ccc_handle == 21 && subscription.value_handle == 19);
    assert(!ble_central_is_connected() && paused);
    subscription.subscribe(&pad, 0, &subscription);
    assert(!ble_central_is_connected() && !paused && ready_count == 0 && phase == WAIT_INPUT);
    uint8_t frame[16] = {0};
    notify(&pad, &subscription, frame, 14);
    assert(!received && !save_work.pending && !ble_central_is_connected());
    notify(&pad, &subscription, frame, 16);
    assert(received == 1 && save_work.pending && ready_count == 1 && ble_central_is_connected());
    save_work.fn(NULL);
    assert(kb_match_name((const uint8_t *)"KW 7100 MINI BT", 15, false));
    assert(!kb_match_name((const uint8_t *)"Other Keyboard", 14, false));
    assert(!kb_pair());
    kb_tick();
    kb_fixture(true);
    assert(kb_saved() && ble_central_is_connected() && robot_is_controller_connected());
    assert(ks.value_handle != subscription.value_handle && controller != kb_conn);
    kb_key(0);
    kb_key(0x05);
    kb_key(0);
    kb_key(0x3e);
    kb_key(0x3e);
    kb_key(0);
    kb_key(0x3f);
    kb_key(0);
    assert(commands[KB_RECORD] == 1 && commands[KB_VIEW] == 1);
    kb_key(0x2c);
    assert(kb_block_motion() && commands[KB_STOP] == 1);
    kb_key(0);
    assert(!kb_block_motion());
    kb_disconnected(&cherry, 19);
    assert(ble_central_is_connected() && controller == &pad);
    clock_ms += 4000;
    kb_tick();
    kb_fixture(false);
    assert(input_id == 7 && ks.value_handle == 39 && !kb_activated());
    assert(!kb_reports() && !kb_rejected());
    ks.notify(&cherry, &ks, (uint8_t[]){0}, 1);
    assert(kb_rejected() == 1 && !kb_reports() && !kb_activated());
    kb_key(0x29);
    assert(kb_reports() == 1 && !kb_activated());
    kb_key(0);
    assert(commands[KB_STOP] == 2 && kb_activated() && kb_reports() == 2);
    assert(kb_decode(&keys, (uint8_t[]){5, 0, 0, 0x3e, 0, 0, 0, 0, 0}, 9, 7) < 0);
    assert(kb_decode(&keys, (uint8_t[]){0, 0, 1, 0, 0, 0, 0, 0}, 8, 7) < 0);
    assert(kb_decode(&keys, (uint8_t[]){7, 0, 0, 0x3e, 0, 0, 0, 0, 0}, 9, 7) == KB_RECORD);
    assert(kb_decode(&keys, (uint8_t[]){0, 0, 0x2c, 0x3e, 0, 0, 0, 0}, 8, 7) == KB_STOP);
    kb_key(0);
    assert(kb_decode(&keys, (uint8_t[]){8, 0, 0x15, 0, 0, 0, 0, 0}, 8, 0) == KB_RECORD);
    kb_key(0);
    assert(kb_decode(&keys, (uint8_t[]){0x80, 0, 0x2b, 0, 0, 0, 0, 0}, 8, 0) == KB_VIEW);
    kb_key(0);
    assert(kb_decode(&keys, (uint8_t[]){4, 0, 0x52, 0, 0, 0, 0, 0}, 8, 0) ==
           (KB_FORWARD | KB_FINE));
    assert(kb_decode(&keys, (uint8_t[]){4, 0, 0x52, 0x51, 0, 0, 0, 0}, 8, 0) == KB_RELEASE);
    kb_key(0);
    assert(!kb_decode(&keys, (uint8_t[]){8, 0, 0x04, 0, 0, 0, 0, 0}, 8, 0));
    kb_key(0);
    assert(!kb_report_id((const uint8_t[]){0x05}, 1, &input_id));
    disconnected(&pad, 8);
    assert(reconnect_work.pending && releases == 2 && kb_status() == KB_READY);
    /* Lose volatile profiles like a reboot, reload NVS, then let startup request the connection. */
    memset(gamepads, 0, sizeof(gamepads));
    assert(!ble_central_has_bonded_controller());
    assert(!ble_central_init(&cbs) && ble_central_has_bonded_controller());
    assert(!ble_central_start_reconnect());
    reconnect_work.fn(NULL);
    scanned(&b, 0, BT_GAP_ADV_TYPE_ADV_IND, &xbox);
    assert(!controller);
    scanned(&a, 0, BT_GAP_ADV_TYPE_ADV_DIRECT_IND, &empty);
    assert(controller && !manual && accept_pairing(controller, NULL) != 0);
    connected(&pad, 0);
    security_changed(&pad, 1, BT_SECURITY_ERR_PAIR_NOT_ALLOWED);
    assert(drop && phase == CLOSING);
    disconnected(&pad, 8);
    assert(!ble_central_forget_gamepads() && !bonded[a] && bonded[9]);
    assert(!ble_central_start_scan());
    timeout_work.fn(NULL);
    assert(!paused && phase == IDLE && robot_get_state() == ROBOT_STATE_IDLE);
    /* Replay the real Xbox trace. Missing keys alone and expired confirmation
     * must leave both the old controller and unrelated peers untouched. */
    bonded[a] = bonded[b] = true;
    for (int attempt = 0; attempt < 2; attempt++) {
        assert(!ble_central_start_scan());
        assert(bonded[a] && bonded[b] && bonded[9]);
        scanned(&a, -39, BT_GAP_ADV_TYPE_ADV_IND, &empty);
        scanned(&a, -39, BT_GAP_ADV_TYPE_SCAN_RSP, &xbox);
        connected(&pad, 0);
        security_changed(&pad, 1, BT_SECURITY_ERR_PIN_OR_KEY_MISSING);
        assert(repair_pending && bonded[a]);
        disconnected(&pad, 22);
        assert(phase == IDLE && !retry && bonded[a]);
        clock_ms += attempt ? 1500 : 91000;
    }
    assert(!ble_central_start_scan());
    assert(!bonded[a] && bonded[b] && bonded[9] && repair_scan);
    scanned(&b, -12, BT_GAP_ADV_TYPE_ADV_IND, &xbox);
    assert(!controller);
    scanned(&a, -38, BT_GAP_ADV_TYPE_ADV_IND, &xbox);
    assert(controller == &pad && pad.addr == a);
    connected(&pad, 0);
    bonded[a] = true;
    security_changed(&pad, 2, 0);
    assert(phase == SERVICE);
    disconnected(&pad, 22);
    assert(!repair_pending && bonded[a] && bonded[b] && bonded[9]);
    assert(!start_scan(false));
    profile = CONTROLLER_XBOX;
    controller = &pad;
    atomic_set(&phase, SECURING);
    security_changed(&pad, 1, BT_SECURITY_ERR_PIN_OR_KEY_MISSING);
    disconnected(&pad, 22);
    assert(!repair_pending && bonded[a] && bonded[b] && bonded[9]);
    assert(!ble_central_start_scan());
    scanned(&a, -43, BT_GAP_ADV_TYPE_ADV_IND, &xbox);
    connected(&pad, 0);
    security_changed(&pad, 2, 0);
    emit(10, 0, &(struct bt_gatt_service_val){30});
    emit(11, 0, &(struct bt_gatt_chrc){BT_UUID_HIDS_REPORT, 16, 12});
    emit(0, 0, NULL);
    emit(13, BT_UUID_GATT_CCC, NULL);
    emit(14, BT_UUID_HIDS_REPORT_REF, NULL);
    emit(0, 0, NULL);
    read_ref.func(&pad, 0, &read_ref, (uint8_t[]){1, 1}, 2);
    subscription.subscribe(&pad, 0, &subscription);
    timeout_work.fn(NULL);
    assert(phase == CLOSING && !ble_central_is_connected() && ready_count == 1);
    disconnected(&pad, 22);
    assert(repair_pending && bonded[a] && bonded[9]);
    puts("PASS: encrypted Xbox session without input does not arm motors");
    gamepads[0] = (struct gamepad){.addr = a, .type = CONTROLLER_XBOX};
    assert(!start_scan(false));
    timeout_work.fn(NULL);
    assert(controller == &pad && pad.addr == a && phase == CONNECTING && !manual);
    assert(accept_pairing(controller, NULL) == BT_SECURITY_ERR_PAIR_NOT_ALLOWED);
    connected(&pad, 0);
    security_changed(&pad, 2, 0);
    assert(phase == SERVICE);
    emit(10, 0, &(struct bt_gatt_service_val){30});
    emit(11, 0, &(struct bt_gatt_chrc){BT_UUID_HIDS_REPORT, 16, 12});
    emit(0, 0, NULL);
    emit(13, BT_UUID_GATT_CCC, NULL);
    emit(14, BT_UUID_HIDS_REPORT_REF, NULL);
    emit(0, 0, NULL);
    read_ref.func(&pad, 0, &read_ref, (uint8_t[]){1, 1}, 2);
    subscription.subscribe(&pad, 0, &subscription);
    assert(!ble_central_is_connected() && phase == WAIT_INPUT);
    notify(&pad, &subscription, frame, 16);
    assert(ble_central_is_connected() && ready_count == 2 && received == 2);
    disconnected(&pad, 8);
    assert(bonded[a] && bonded[9] && reconnect_work.pending);
    bonded[a] = false;
    assert(!start_scan(false));
    timeout_work.fn(NULL);
    assert(!controller && phase == IDLE);
    assert(kb_saved() && kb_status() == KB_READY);
    kb_disconnected(&cherry, 19);
    clock_ms += 4000;
    kb_tick();
    assert(kb_status() == KB_SEARCH);
    kb_yield_scan();
    assert(kb_status() == KB_IDLE);
    assert(!kb_pair());
    kb_tick();
    int peer = 4;
    kb_seen(&peer, 0, BT_GAP_ADV_TYPE_ADV_IND,
            &(struct net_buf_simple){{BT_DATA_NAME_COMPLETE, (uint8_t *)"KW 7100 MINI BT", 15}});
    kb_connected(&cherry, 0);
    kb_secured(&cherry, 2, 0);
    assert(kb_status() == KB_CLOSING && kb_block_motion());
    kb_disconnected(&cherry, 22);
    assert(kb_status() == KB_IDLE);
    puts("PASS: independent keyboard, passkey, boot and report protocol, keyboard survives gamepad "
         "loss");
    puts("PASS: direct reconnect after silent scan uses only a still-bonded Xbox identity");
    puts("PASS: Xbox key recovery requires a second manual request, scoped to one peer");
    puts("PASS: simulated BLE discovery, subscription, reconnect, failure, reset, timeout");
}
