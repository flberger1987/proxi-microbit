/* SPDX-License-Identifier: Apache-2.0 */
/* Dedicated boot mode for micro:bit V2. The normal Zephyr ADC driver remains
 * deferred for this boot. TIMER0/1 belong to BLE, TIMER4 to the LED matrix. */
#include "ir_probe.h"
#include "boot_control.h"
#include "motor_driver.h"
#include "smp_bt.h"
#include <zephyr/kernel.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/clock_control/nrf_clock_control.h>
#include <zephyr/display/mb_display.h>
#include <zephyr/bluetooth/conn.h>
#include <zephyr/bluetooth/gatt.h>
#include <zephyr/bluetooth/services/nus.h>
#include <zephyr/sys/byteorder.h>
#include <gpiote_nrfx.h>
#include <helpers/nrfx_gppi.h>
#include <string.h>

BUILD_ASSERT(DT_PROP(DT_NODELABEL(adc), zephyr_deferred_init));
BUILD_ASSERT(!DT_NODE_HAS_STATUS(DT_NODELABEL(timer2), okay));
BUILD_ASSERT(!DT_NODE_HAS_STATUS(DT_NODELABEL(timer3), okay));
#define P12 12
#define REG_ADDR(r) ((uint32_t)(uintptr_t)&(r))
#define HEADER 10
#define MAGIC 0xd5

static nrfx_gpiote_t *const gpio = &GPIOTE_NRFX_INST_BY_NODE(DT_NODELABEL(gpiote));
enum route { COUNT, SAMPLE, DMA_STOP, LIMIT_STOP, STEP_ON, STEP_OFF, MODULATE, ROUTE_COUNT };
static nrfx_gppi_handle_t links[ROUTE_COUNT];
static int16_t samples[PROBE_MAX_SAMPLES] __aligned(4);
static const uint8_t gains[] = {
    SAADC_CH_CONFIG_GAIN_Gain4, SAADC_CH_CONFIG_GAIN_Gain2, SAADC_CH_CONFIG_GAIN_Gain1,
    SAADC_CH_CONFIG_GAIN_Gain1_2, SAADC_CH_CONFIG_GAIN_Gain1_4, SAADC_CH_CONFIG_GAIN_Gain1_6
};

struct request {
    struct bt_conn *conn;
    uint16_t id, code;
    uint8_t side, gain;
};
K_MSGQ_DEFINE(probe_queue, sizeof(struct request), 1, 4);

bool ir_probe_requested(void)
{
    static const struct gpio_dt_spec a = GPIO_DT_SPEC_GET(DT_ALIAS(sw0), gpios);
    static const struct gpio_dt_spec b = GPIO_DT_SPEC_GET(DT_ALIAS(sw1), gpios);
    /* gpio-keys has already configured the active-low buttons. */
    if (!gpio_is_ready_dt(&a) || !gpio_is_ready_dt(&b)) return false;
    for (int i = 0; i < 5; i++) {
        if (gpio_pin_get_dt(&a) != 1 || gpio_pin_get_dt(&b) != 0) return false;
        k_msleep(15);
    }
    return true;
}

static int hardware_init(void)
{
    static struct onoff_client client;
    struct onoff_manager *hf = z_nrf_clock_control_get_onoff(CLOCK_CONTROL_NRF_SUBSYS_HF);
    if (!hf || device_is_ready(DEVICE_DT_GET(DT_NODELABEL(adc)))) return -EBUSY;
    sys_notify_init_spinwait(&client.notify);
    int rc = onoff_request(hf, &client);
    if (rc < 0) return rc;
    int result;
    for (int i = 0; ; ++i) {
        if (!sys_notify_fetch_result(&client.notify, &result)) break;
        if (i == 100) return -ETIMEDOUT;
        k_msleep(1);
    }
    if (result) return result;

    nrf_gpio_cfg_default(2);  /* AIN0 */
    nrf_gpio_cfg_default(3);  /* AIN1 */
    uint8_t channel;
    rc = nrfx_gpiote_channel_alloc(gpio, &channel);
    if (rc) return rc;
    const nrfx_gpiote_output_config_t output = {
        .drive = NRF_GPIO_PIN_S0S1, .input_connect = NRF_GPIO_PIN_INPUT_DISCONNECT,
        .pull = NRF_GPIO_PIN_NOPULL,
    };
    const nrfx_gpiote_task_config_t task = {
        .task_ch = channel, .polarity = NRF_GPIOTE_POLARITY_TOGGLE, .init_val = 0,
    };
    rc = nrfx_gpiote_output_configure(gpio, P12, &output, &task);
    if (rc) return rc;
    nrfx_gpiote_out_task_enable(gpio, P12);
    nrfx_gpiote_clr_task_trigger(gpio, P12);

    NRF_TIMER2->MODE = TIMER_MODE_MODE_Timer;
    NRF_TIMER2->PRESCALER = 4;  /* 16 MHz / 16 = 1 MHz */
    NRF_TIMER2->BITMODE = TIMER_BITMODE_BITMODE_16Bit;
    NRF_TIMER2->SHORTS = TIMER_SHORTS_COMPARE0_CLEAR_Msk;
    NRF_TIMER3->MODE = TIMER_MODE_MODE_Counter;
    NRF_TIMER3->BITMODE = TIMER_BITMODE_BITMODE_16Bit;
    NRF_TIMER3->SHORTS = 0;
    /* Count actual tick boundaries independently of SAADC. DMA completion
     * normally stops TIMER2 first. If it misses a trigger, CC2 forces a stop
     * and P12 low even if the BLE stack is preempting the CPU. */
    const uint32_t events[ROUTE_COUNT] = {
        [COUNT] = REG_ADDR(NRF_TIMER2->EVENTS_COMPARE[0]),
        [SAMPLE] = REG_ADDR(NRF_TIMER2->EVENTS_COMPARE[1]),
        [DMA_STOP] = REG_ADDR(NRF_SAADC->EVENTS_END),
        [LIMIT_STOP] = REG_ADDR(NRF_TIMER3->EVENTS_COMPARE[2]),
        [STEP_ON] = REG_ADDR(NRF_TIMER3->EVENTS_COMPARE[0]),
        [STEP_OFF] = REG_ADDR(NRF_TIMER3->EVENTS_COMPARE[1]),
        [MODULATE] = REG_ADDR(NRF_TIMER2->EVENTS_COMPARE[0])
    };
    const uint32_t tasks[ROUTE_COUNT] = {
        [COUNT] = REG_ADDR(NRF_TIMER3->TASKS_COUNT),
        [SAMPLE] = REG_ADDR(NRF_SAADC->TASKS_SAMPLE),
        [DMA_STOP] = REG_ADDR(NRF_TIMER2->TASKS_STOP),
        [LIMIT_STOP] = REG_ADDR(NRF_TIMER2->TASKS_STOP),
        [STEP_ON] = nrfx_gpiote_set_task_address_get(gpio, P12),
        [STEP_OFF] = nrfx_gpiote_clr_task_address_get(gpio, P12),
        [MODULATE] = nrfx_gpiote_out_task_address_get(gpio, P12)
    };
    /* Use the shared allocator so the radio's PPI channels stay untouched. */
    for (size_t i = 0; i < ARRAY_SIZE(links); i++) {
        rc = nrfx_gppi_conn_alloc(events[i], tasks[i], &links[i]);
        if (rc) return rc;
        if (i == DMA_STOP || i == LIMIT_STOP) {
            rc = nrfx_gppi_ep_attach(tasks[STEP_OFF], links[i]);
            if (rc) return rc;
        }
    }
    return 0;
}

static bool wait_for(volatile uint32_t *event, int timeout_ms)
{
    int64_t deadline = k_uptime_get() + timeout_ms;
    while (!*event) {
        if (k_uptime_get() >= deadline) return false;
        k_usleep(100);
    }
    return true;
}

static bool capture(const struct request *req, const struct probe_timing *t)
{
    NRF_SAADC_Type *adc = NRF_SAADC;
    NRF_TIMER2->TASKS_CLEAR = 1;
    NRF_TIMER3->TASKS_CLEAR = 1;
    NRF_TIMER2->CC[0] = t->tick_us;
    NRF_TIMER2->CC[1] = t->trigger_us;
    NRF_TIMER3->CC[0] = t->phase_ticks;
    NRF_TIMER3->CC[1] = 2*t->phase_ticks;
    NRF_TIMER3->CC[2] = t->count;
    NRF_TIMER2->EVENTS_COMPARE[0] = 0;
    NRF_TIMER2->EVENTS_COMPARE[1] = 0;
    NRF_TIMER3->EVENTS_COMPARE[0] = 0;
    NRF_TIMER3->EVENTS_COMPARE[1] = 0;
    NRF_TIMER3->EVENTS_COMPARE[2] = 0;
    nrfx_gpiote_clr_task_trigger(gpio, P12);

    /* A single AIN per burst avoids channel scan skew. No oversampling or
     * gain changes during a trace. SAADC writes signed 12-bit samples to RAM. */
    adc->RESOLUTION = SAADC_RESOLUTION_VAL_12bit;
    adc->OVERSAMPLE = 0;
    adc->SAMPLERATE = 0;
    adc->CH[0].PSELP = req->side ? SAADC_CH_PSELP_PSELP_AnalogInput1 :
                                   SAADC_CH_PSELP_PSELP_AnalogInput0;
    uint32_t tacq = t->acquisition_us == 10 ? SAADC_CH_CONFIG_TACQ_10us :
                                             SAADC_CH_CONFIG_TACQ_40us;
    adc->CH[0].CONFIG = (tacq << SAADC_CH_CONFIG_TACQ_Pos) |
                        (gains[req->gain] << SAADC_CH_CONFIG_GAIN_Pos);
    adc->RESULT.PTR = (uint32_t)(uintptr_t)samples;
    adc->RESULT.MAXCNT = t->count;
    adc->EVENTS_STARTED = adc->EVENTS_END = adc->EVENTS_STOPPED = 0;
    adc->ENABLE = SAADC_ENABLE_ENABLE_Enabled;
    adc->TASKS_START = 1;
    bool ok = wait_for(&adc->EVENTS_STARTED, 5);
    if (ok) {
        for (size_t i = COUNT; i <= LIMIT_STOP; i++) nrfx_gppi_conn_enable(links[i]);
        if (req->code <= 1) {
            nrfx_gppi_conn_enable(links[STEP_ON]);
            nrfx_gppi_conn_enable(links[STEP_OFF]);
        } else {
            nrfx_gppi_conn_enable(links[MODULATE]);
        }
        NRF_TIMER3->TASKS_START = 1;
        NRF_TIMER2->TASKS_START = 1;
        ok = wait_for(&adc->EVENTS_END, 5 + DIV_ROUND_UP(t->count*t->tick_us, 1000));
    }
    NRF_TIMER2->TASKS_STOP = 1;
    NRF_TIMER3->TASKS_CAPTURE[3] = 1;
    NRF_TIMER3->TASKS_STOP = 1;
    for (size_t i = 0; i < ARRAY_SIZE(links); i++) nrfx_gppi_conn_disable(links[i]);
    nrfx_gpiote_clr_task_trigger(gpio, P12);
    __DMB();
    ok = ok && adc->RESULT.AMOUNT == t->count && !NRF_TIMER3->EVENTS_COMPARE[2] &&
         NRF_TIMER3->CC[3] == t->count - 1U;
    adc->TASKS_STOP = 1;
    bool stopped = wait_for(&adc->EVENTS_STOPPED, 5);
    adc->ENABLE = SAADC_ENABLE_ENABLE_Disabled;
    return ok && stopped;
}

static void receive(struct bt_conn *conn, const void *buf, uint16_t len, void *ctx)
{
    ARG_UNUSED(ctx);
    const uint8_t *p = buf;
    if (len == 5 && !memcmp(buf, "LINK?", 5)) {
        smp_bt_link_info(conn, 'P');
        return;
    }
    if (len == 4 && !memcmp(buf, "IRP?", 4)) {
        static const char id[] = "IRP1:P12:4:2000";
        bt_nus_send(conn, id, sizeof(id)-1);
        return;
    }
    if (len != 10 || memcmp(buf, "IRP1", 4)) return;
    struct request req = {
        .conn = bt_conn_ref(conn), .id = sys_get_le16(&p[4]),
        .side = p[6], .gain = p[7], .code = sys_get_le16(&p[8])
    };
    if (k_msgq_put(&probe_queue, &req, K_NO_WAIT)) bt_conn_unref(req.conn);
}

static atomic_t notifications;
static void subscribed(bool enabled, void *ctx)
{
    ARG_UNUSED(ctx);
    atomic_set(&notifications, enabled);
}
static struct bt_nus_cb callbacks = { .received = receive, .notif_enabled = subscribed };

static void send_samples(const struct request *req, uint8_t status, unsigned count)
{
    uint8_t packet[180] = { MAGIC, status };
    sys_put_le16(req->id, packet+2);
    packet[4] = req->side;
    packet[5] = req->gain;
    sys_put_le16(req->code, packet+6);
    uint16_t mtu = bt_gatt_get_mtu(req->conn);
    if (mtu < 23) return;
    unsigned per_packet = (MIN(sizeof(packet), mtu - 3U) - HEADER) / 2;
    unsigned pos = 0;
    do {
        unsigned n = MIN(count - pos, per_packet);
        sys_put_le16(pos, packet+8);
        for (unsigned i = 0; i < n; i++) {
            sys_put_le16((uint16_t)samples[pos+i], packet+HEADER+2*i);
        }
        int rc = -ENOMEM;
        for (int tries = 0; tries < 40 && (rc == -ENOMEM || rc == -EAGAIN); tries++) {
            rc = bt_nus_send(req->conn, packet, HEADER+2*n);
            if (rc) k_msleep(5);
        }
        if (rc) return;
        pos += n;
    } while (pos < count);
}

int ir_probe_run(void)
{
    /* Boot-only path. No drive thread, auto-pairing, OTA, or normal IR loop. */
    if (motor_driver_init()) return -ENODEV;
    motor_enable(false);
    int rc = hardware_init();
    if (rc) return rc;
    rc = bt_nus_cb_register(&callbacks, NULL);
    if (rc) return rc;
    rc = smp_bt_init();
    if (rc) return rc;
    rc = boot_control_confirm_boot();
    if (rc) return rc;
    struct mb_display *disp = mb_display_get();
    if (disp) mb_display_print(disp, MB_DISPLAY_MODE_SINGLE, SYS_FOREVER_MS, "I");
    printk("IRP1: P12 probe ready\n");
    int64_t next = 0;
    while (true) {
        struct request req;
        struct probe_timing t;
        k_msgq_get(&probe_queue, &req, K_FOREVER);
        if (req.side > 1 || req.gain >= ARRAY_SIZE(gains) || !probe_plan(req.code, &t)) {
            send_samples(&req, 1, 0);
        } else {
            /* Limit sustained on-time to <= 1%. Dephase bursts from room lights. */
            int64_t wait = next - k_uptime_get();
            k_msleep(MAX(wait, 0) + (req.id * 7U) % 19U);
            struct bt_conn_info info;
            if (atomic_get(&notifications) && !bt_conn_get_info(req.conn, &info) &&
                info.state == BT_CONN_STATE_CONNECTED) {
                if (disp) mb_display_stop(disp);
                bool ok = capture(&req, &t);
                next = k_uptime_get() + DIV_ROUND_UP(t.on_us, 10);
                send_samples(&req, ok ? 0 : 2, ok ? t.count : 0);
            }
        }
        bt_conn_unref(req.conn);
    }
}
