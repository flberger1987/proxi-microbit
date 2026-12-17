/* SPDX-License-Identifier: Apache-2.0 */
/* Host-only adapter for the dashboard demo and tests. The real sensor thread
 * calculations and wire encoding run here. Hardware and flash are in memory. */
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>
#include <errno.h>
#include "robot_state.h"
#define __packed __attribute__((packed))
#define BUILD_ASSERT(x) _Static_assert(x, #x)
#define SETTINGS_STATIC_HANDLER_DEFINE(...)
#define printk(...) ((void)0)
typedef void *k_tid_t;
typedef int atomic_t;
typedef int atomic_val_t;
typedef int k_spinlock_key_t;
struct k_spinlock {
    int unused;
};
struct bt_conn {
    int unused;
};
typedef int (*settings_read_cb)(void *, void *, size_t);
#define atomic_get(x) (*(x))
#define atomic_clear(x) (*(x) = 0)
static int atomic_set(atomic_t *v, int x)
{
    int old = *v;
    *v = x;
    return old;
}
#define atomic_cas(x, a, b) (*(x) == (a) && (atomic_set(x, b), true))
#define k_spin_lock(x) ((void)(x), 0)
#define k_spin_unlock(x, y) ((void)(x), (void)(y))
static uint32_t clock_ms;
static int8_t drive, rotation;
static bool linked, write_fault;
static uint8_t nvs[256], wire[128];
static size_t stored, length;
static uint32_t k_uptime_get_32(void) { return clock_ms; }
enum robot_state robot_get_state(void) { return linked ? ROBOT_STATE_CONNECTED : ROBOT_STATE_IDLE; }
bool smp_bt_is_connected(void) { return true; }
bool motor_is_active(void) { return linked; }
void motor_get_duty(int8_t *walk, int8_t *turn)
{
    *walk = drive;
    *turn = rotation;
}
static uint32_t crc32_ieee(const uint8_t *data, size_t len)
{
    uint32_t crc = 0xffffffff;
    while (len--) {
        crc ^= *data++;
        for (int i = 0; i < 8; i++)
            crc = (crc >> 1) ^ ((crc & 1) ? 0xedb88320U : 0);
    }
    return ~crc;
}
static int settings_save_one(const char *key, const void *p, size_t n)
{
    (void)key;
    if (write_fault || n > sizeof(nvs))
        return -EIO;
    memcpy(nvs, p, n);
    stored = n;
    return 0;
}
static int bt_nus_send(struct bt_conn *c, const void *p, size_t n)
{
    (void)c;
    if (length + n > sizeof(wire))
        return -ENOMEM;
    memcpy(wire + length, p, n);
    length += n;
    return 0;
}
#include "mag_service.c"

static int fetch(void *p, void *dst, size_t n)
{
    memcpy(dst, p, n);
    return (int)n;
}

int sim_load(int damage)
{
    if (!stored)
        return -1;
    if (damage)
        nvs[5] ^= 1;
    int ret = load_profile("profile1", stored, fetch, nvs);
    if (damage)
        nvs[5] ^= 1;
    return ret;
}
void sim_fault(int value) { write_fault = value; }
void sim_gap(uint32_t ms)
{
    clock_ms += ms;
    mag_service_tick();
}
int sim_command(const char *cmd)
{
    if (!strcmp(cmd, "CAL"))
        return sensors_start_calibration();
    return mag_service_command(NULL, cmd);
}
int sim_sample(int16_t *xyz, int16_t *acc, int paired, int walk, int turn, uint8_t *out)
{
    mag_service_start();
    clock_ms += 50;
    linked = paired;
    drive = walk;
    rotation = turn;
    mag_service_command(NULL, "MAG?");
    mag_service_tick();
    float field[3] = {xyz[0] * .001f, xyz[1] * .001f, xyz[2] * .001f};
    mag_service_sample(field, acc);
    length = 0;
    mag_service_stream();
    memcpy(out, wire, length);
    return (int)length;
}
