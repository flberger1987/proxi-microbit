/* SPDX-License-Identifier: Apache-2.0
 * Host-only Zephyr subset. One firmware task runs at a time until its next
 * blocking call. No radio, physical flash, GPIO or host audio access. */
#pragma once
#include <assert.h>
#include <errno.h>
#include <math.h>
#include <stdlib.h>
#include <stdint.h>
#include <stdbool.h>
#include <stdio.h>
#include <string.h>
#include <stddef.h>
#include <pthread.h>
#include <sys/types.h>
#define ARG_UNUSED(x) ((void)(x))
#define ARRAY_SIZE(x) (sizeof(x) / sizeof((x)[0]))
#define MAX(a, b) ((a) > (b) ? (a) : (b))
#define MIN(a, b) ((a) < (b) ? (a) : (b))
#define CLAMP(x, a, b) MIN(MAX(x, a), b)
#define BIT(b) (1u << (b))
#define BUILD_ASSERT(e, ...) _Static_assert((e), #e)
#define __packed __attribute__((packed))
#define printk(...)                                                                                \
    do {                                                                                           \
        if (0)                                                                                     \
            printf(__VA_ARGS__);                                                                   \
    } while (0)
typedef int atomic_t, atomic_val_t;
static inline int atomic_set(int *x, int y)
{
    int old = *x;
    *x = y;
    return old;
}
#define atomic_get(x) (*(x))
#define atomic_set_bit(x, b) (*(x) |= 1 << (b))
#define atomic_cas(x, a, b) (*(x) == (a) && (atomic_set(x, b), true))
#define atomic_clear(x) atomic_set(x, 0)
#define atomic_inc(x) ((*(x))++)
#define ATOMIC_INIT(x) (x)
struct k_spinlock {
    int level;
};
typedef int k_spinlock_key_t;
#define k_spin_lock(x) ((x)->level++)
#define k_spin_unlock(x, n) assert(--(x)->level == (n))
#define K_MUTEX_DEFINE(x) int x
#define k_mutex_lock(x, t) (++*(x))
#define k_mutex_unlock(x) assert(--*(x) >= 0)
#define K_SEM_DEFINE(x, a, b) int x __attribute__((unused))
#define K_NO_WAIT 0
#define K_FOREVER (-1)
#define K_MSEC(x) ((int64_t)(x) * 1000)
#define K_TIMEOUT_ABS_MS(x) (K_MSEC(x) - (int64_t)vp_us)
#define k_uptime_get() ((int64_t)(vp_us / 1000))
#define k_uptime_get_32() ((uint32_t)k_uptime_get())
#define k_uptime_ticks() vp_us
#define k_ticks_to_us_floor32(t) ((uint32_t)(t))
#define k_msleep(x) k_sleep(K_MSEC(x))
#define k_usleep(x) k_sleep(x)
extern uint64_t vp_us;
void k_sleep(int64_t);
struct k_msgq {
    uint8_t *data;
    size_t len, capacity, count, head;
};
#define K_MSGQ_DEFINE(n, s, c, a)                                                                  \
    static uint8_t n##_data[(s) * (c)];                                                            \
    struct k_msgq n = {n##_data, s, c, 0, 0}
int k_msgq_get(struct k_msgq *, void *, int64_t);
int k_msgq_put(struct k_msgq *, const void *, int64_t);
void k_msgq_purge(struct k_msgq *);
typedef void (*vp_entry)(void *, void *, void *);
struct k_thread {
    pthread_t worker;
    pthread_cond_t cv;
    const char *name;
    vp_entry entry;
    uint64_t due, cycles;
    int priority;
    bool suspended;
    struct k_msgq *waiting;
    struct {
        size_t size;
    } stack_info;
};
typedef struct k_thread *k_tid_t;
#define K_THREAD_STACK_DEFINE(n, s) static uint8_t n[s] __attribute__((unused))
#define K_THREAD_STACK_SIZEOF(n) sizeof(n)
k_tid_t vp_start(k_tid_t, size_t, vp_entry, int);
#define k_thread_create(t, s, z, f, a, b, c, p, u, d) vp_start(t, z, f, p)
#define k_thread_name_set(t, n) ((t)->name = n)
#define k_thread_name_get(t) ((t)->name)
#define k_thread_suspend(t) ((t)->suspended = true)
#define k_thread_resume(t) ((t)->suspended = false)
#define CONFIG_THREAD_MONITOR 1
#define CONFIG_THREAD_STACK_INFO 1
#define CONFIG_SCHED_THREAD_USAGE 1
/* Synthetic scheduling counters for the optional thread diagnostics. */
#define CONFIG_SYS_CLOCK_HW_CYCLES_PER_SEC 1000000
typedef struct {
    uint64_t execution_cycles;
} k_thread_runtime_stats_t;
#define k_thread_runtime_stats_get(t, s) ((s)->execution_cycles = (t)->cycles, 0)
#define k_thread_stack_space_get(t, p) (*(p) = (t)->stack_info.size / 2, 0)
void k_thread_foreach(void (*cb)(const struct k_thread *, void *), void *);
struct k_work {
    void (*fn)(struct k_work *);
};
struct k_work_q {
    struct k_thread thread;
};
struct k_work_delayable {
    void (*fn)(struct k_work *);
    bool pending;
};
struct k_work_sync {
    int x;
};
#define k_work_queue_init(q) ((void)(q))
#define k_work_queue_start(q, s, n, p, o) ((q)->thread.stack_info.size = n)
#define k_work_init(w, f) ((w)->fn = f)
void vp_submit_work(struct k_work *w);
#define k_work_submit_to_queue(q, w) vp_submit_work(w)
#define k_work_init_delayable(w, f) ((w)->fn = f)
#define k_work_reschedule(w, t) ((w)->pending = true)
#define k_work_schedule(w, t) ((w)->fn(NULL))
#define k_work_cancel_delayable(w) ((w)->pending = false)
#define k_work_cancel_delayable_sync(w, s) ((void)(s), (w)->pending = false)
typedef int (*settings_read_cb)(void *, void *, size_t);
#define SETTINGS_STATIC_HANDLER_DEFINE(n, s, g, set, c, exp)                                       \
    int vp_load_##n(const char *k, size_t l, settings_read_cb cb, void *arg)                       \
    {                                                                                              \
        return set(k, l, cb, arg);                                                                 \
    }                                                                                              \
    int vp_save_##n(int (*cb)(const char *, const void *, size_t))                                 \
    {                                                                                              \
        int (*save)(int (*)(const char *, const void *, size_t)) = exp;                            \
        return save ? save(cb) : 0;                                                                \
    }
int settings_load(void);
int vp_load_pid(const char *, size_t, settings_read_cb, void *);
int vp_save_pid(int (*save)(const char *, const void *, size_t));
int settings_save_one(const char *, const void *, size_t);
ssize_t settings_load_one(const char*,void*,size_t);

struct device {
    const char *name;
};
extern struct device vp_device, vp_motor_device;
extern bool vp_motor_missing;
#define DEVICE_DT_GET_ONE(x) (&vp_device)
#define DEVICE_DT_GET(x) (&vp_device)
#define DT_PROP_OR(n, k, d) d
#define DT_NODE_EXISTS(n) 1
#define DT_ALIAS(n) VP_##n
#define device_is_ready(d) ((d) != NULL && ((d) != &vp_motor_device || !vp_motor_missing))
enum { VP_walk_fwd, VP_walk_bwd, VP_turn_left, VP_turn_right, VP_pwm_led0 };
struct pwm_dt_spec {
    struct device *dev;
    int port;
};
#define PWM_DT_SPEC_GET(x) {(x) == VP_pwm_led0 ? &vp_device : &vp_motor_device, x}
int pwm_set_dt(const struct pwm_dt_spec *, uint32_t, uint32_t);
#define pwm_set_pulse_dt(s, x) pwm_set_dt(s, 0, x)
#define GPIO_OUTPUT_LOW 0
#define gpio_pin_configure(d, n, v) gpio_pin_set(d, n, v)
int gpio_pin_set(const struct device *, int, int);
enum adc_gain {
    ADC_GAIN_4 = 1,
    ADC_GAIN_2 = 2,
    ADC_GAIN_1 = 4,
    ADC_GAIN_1_2 = 8,
    ADC_GAIN_1_4 = 16,
    ADC_GAIN_1_6 = 24
};
enum { ADC_REF_INTERNAL, SAADC_CH_PSELP_PSELP_AnalogInput0, SAADC_CH_PSELP_PSELP_AnalogInput1 };
#define ADC_ACQ_TIME(u, t) t
struct adc_channel_cfg {
    enum adc_gain gain;
    int reference, acquisition_time, channel_id, input_positive;
};
struct adc_sequence {
    void *buffer;
    size_t buffer_size;
    int resolution, oversampling, channels;
};
int adc_channel_setup(const struct device *, const struct adc_channel_cfg *);
int adc_read(const struct device *, const struct adc_sequence *);
struct sensor_value {
    int val1, val2;
    double value;
};
enum { SENSOR_CHAN_ACCEL_XYZ, SENSOR_CHAN_MAGN_XYZ };
#define sensor_attr_set(d, c, a, o) ((o)->val1 == 100 ? 0 : -EINVAL)
#define sensor_sample_fetch_chan(d, c) 0
#define sensor_sample_fetch(d) 0
#define sensor_value_to_double(x) ((x)->value)
int sensor_channel_get(const struct device *, int, struct sensor_value *);
struct i2c_dt_spec {
    int unused;
};
#define I2C_DT_SPEC_GET(x) {0}
int i2c_reg_read_byte_dt(const struct i2c_dt_spec *, int, uint8_t *);
struct mb_image {
    uint8_t row[5];
};
struct mb_display {
    int frames;
    uint32_t leds;
};
#define MB_IMAGE(...) {{0}}
enum {
    MB_DISPLAY_MODE_SCROLL,
    MB_DISPLAY_MODE_DEFAULT,
    MB_DISPLAY_FLAG_LOOP,
    MB_DISPLAY_MODE_SINGLE,
    SYS_FOREVER_MS
};
struct mb_display *mb_display_get(void);
#define mb_display_print(d, ...) ((d)->frames++)
static inline void vp_matrix(struct mb_display *screen, const struct mb_image *image)
{
    screen->frames++;
    screen->leds = 0;
    for (unsigned i=0; i<5; ++i)
        screen->leds = (screen->leds << 5) | (image->row[i] & 31);
}
#define mb_display_image(d, m, t, i, n) vp_matrix((d),(i))
struct input_event {
    int sync, code, value;
};
enum { INPUT_KEY_A, INPUT_KEY_B };
#define INPUT_CALLBACK_DEFINE(a, f, b)                                                             \
    void vp_key(int code, int value)                                                               \
    {                                                                                              \
        struct input_event evt = {1, code, value};                                                 \
        f(&evt, NULL);                                                                             \
    }
void vp_key(int, int);
int flash_read(const struct device *, uint32_t, void *, size_t);
int flash_erase(const struct device *, uint32_t, size_t);
int flash_write(const struct device *, uint32_t, const void *, size_t);
uint32_t crc32_ieee_update(uint32_t, const uint8_t *, size_t);
#define crc32_ieee(p, n) crc32_ieee_update(0, p, n)
extern bool vp_reboot;
#define sys_reboot(x) (vp_reboot = true)
#define CONFIG_BT_DEVICE_NAME "Ozzy"
#define __aligned(x) __attribute__((aligned(x)))
#define CONFIG_BT_MAX_PAIRED 4
#include "radio_types.h"
#define bt_conn_unref(c) ((void)(c))
#define BT_UUID_NUS_SRV_VAL 0
#define bt_gatt_get_mtu(c) 247
struct bt_conn_info {
    int role;
    struct { uint32_t interval_us; uint16_t latency, timeout; } le;
};
enum { BT_CONN_ROLE_PERIPHERAL };
#define bt_conn_le_param_update(c, p) ((void)(c), 0)
#define bt_conn_get_info(c, i) (*(i) = (struct bt_conn_info){BT_CONN_ROLE_PERIPHERAL, {30000, 0, 400}}, 0)
#define bt_conn_ref(c) (c)
#define BT_DATA_BYTES(...) {0}
#define BT_DATA(...) {0}
#define bt_enable(c) 0
#define bt_le_adv_start(o, a, b, c, d) ((void)(a), (void)(c), 0)
#define bt_le_adv_stop() 0
struct bt_nus_cb {
    void (*notif_enabled)(bool, void *);
    void (*received)(struct bt_conn *, const void *, uint16_t, void *);
};
extern struct bt_nus_cb *vp_nus;
#define bt_nus_cb_register(c, p) (vp_nus = (c), 0)
int bt_nus_send(struct bt_conn *, const void *, uint16_t);
extern struct conn_cb conn_callbacks;
void vp_pad(bool);
void vp_notify(const uint8_t *, int);
void vp_advance(int);
void vp_shutdown(void);
void vp_physics(uint64_t);
void vp_run_main(void *, void *, void *);
