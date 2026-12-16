/* SPDX-License-Identifier: Apache-2.0 */
/* A single worker owns PWM1. Frequency changes are independent of motor PWM. */
#include "audio.h"
#include "sound_bank.h"
#include "fft_service.h"
#include "mag_service.h"
#include "autonomous_nav.h"
#include "ble_keyboard.h"
#include "ble_central.h"
#include "dance.h"
#include "bench.h"
#include "ir_sensors.h"
#include "motor_driver.h"
#include "sensors.h"
#include <zephyr/kernel.h>
#include <zephyr/drivers/pwm.h>
#include <zephyr/bluetooth/services/nus.h>
#include <stdio.h>
#include <string.h>

K_THREAD_STACK_DEFINE(audio_stack, 1024);
static struct k_thread audio_thread_data;
static const struct pwm_dt_spec speaker = PWM_DT_SPEC_GET(DT_ALIAS(pwm_led0));
static atomic_t volume = ATOMIC_INIT(100), playing, muted, generation;
static bool available;

static void output(unsigned hz, unsigned permille)
{
    if (!available)
        return;
    if (!hz || !permille) {
        pwm_set_pulse_dt(&speaker, 0);
        return;
    }
    uint32_t period = 1000000000U / hz;
    int err = pwm_set_dt(&speaker, period, (uint32_t)((uint64_t)period * permille / 1000));
    if (err)
        pwm_set_pulse_dt(&speaker, 0);
}

static bool allowed(enum sound_event event)
{
    return available && atomic_get(&volume) > 0 && !fft_busy() && !mag_training() &&
           (!atomic_get(&muted) || event == SOUND_CALIBRATION_BEEP ||
            event == SOUND_CALIBRATION_DONE);
}

static void audio_thread_fn(void *a, void *b, void *c)
{
    ARG_UNUSED(a);
    ARG_UNUSED(b);
    ARG_UNUSED(c);
    enum sound_event event;
    while (true) {
        if (k_msgq_get(&sound_q, &event, K_FOREVER))
            continue;
        atomic_val_t id = atomic_get(&generation);
        atomic_set(&playing, 1);
        uint16_t hz, duty;
        int64_t next = k_uptime_get();
        for (unsigned t = 0; allowed(event) && atomic_get(&generation) == id &&
                             sound_frame(event, t, atomic_get(&volume), &hz, &duty);
             ++t) {
            output(hz, duty);
            next += SOUND_TICK_MS;
            k_sleep(K_TIMEOUT_ABS_MS(next));
        }
        output(0, 0);
        atomic_clear(&playing);
    }
}

int audio_init(void)
{
    available = device_is_ready(speaker.dev);
    output(0, 0);
    return available ? 0 : -ENODEV;
}

void audio_start_thread(void)
{
    k_thread_create(&audio_thread_data, audio_stack, K_THREAD_STACK_SIZEOF(audio_stack),
                    audio_thread_fn, NULL, NULL, NULL, 7, 0, K_NO_WAIT);
    k_thread_name_set(&audio_thread_data, "audio");
}

void audio_play(enum sound_event event)
{
    if (!allowed(event))
        return;
    if (event == SOUND_ERROR || event == SOUND_OBSTACLE)
        audio_stop();
    k_msgq_put(&sound_q, &event, K_NO_WAIT);
}

void audio_stop(void)
{
    atomic_inc(&generation);
    k_msgq_purge(&sound_q);
}

void audio_set_muted(bool value)
{
    atomic_set(&muted, value);
    if (value)
        audio_stop();
}

bool audio_is_muted(void) { return atomic_get(&muted) || !atomic_get(&volume); }
bool audio_is_playing(void) { return atomic_get(&playing); }

static int decimal(const char *s)
{
    if (!*s || strlen(s) > 3)
        return -1;
    int v = 0;
    while (*s) {
        if (*s < '0' || *s > '9')
            return -1;
        v = v * 10 + (*s++ - '0');
    }
    return v;
}

/* An authenticated but neutral pad leaves the driver enabled. Check actual
 * PWM rather than confusing a live controller with a moving robot. */
static const char *preview(int event)
{
    if (!event) {
        audio_stop();
        return "SFX:OK\r\n";
    }
    if (event < 0 || event >= SOUND_COUNT)
        return "SFX:INVALID\r\n";
    if (!available)
        return "SFX:DEVICE\r\n";
    if (!atomic_get(&volume))
        return "SFX:MUTED\r\n";
    int8_t walk, turn;
    motor_get_duty(&walk, &turn);
    if (walk || turn || autonav_is_enabled())
        return "SFX:MOTION\r\n";
    if (!ble_stationary_tools_allowed() || dance_active() || bench_active() || kb_pairing() ||
        sensors_is_calibrating() || ir_sensors_is_calibrating() || atomic_get(&muted) ||
        !allowed(event))
        return "SFX:BUSY\r\n";
    audio_stop();
    enum sound_event sound = (enum sound_event)event;
    return k_msgq_put(&sound_q, &sound, K_NO_WAIT) ? "SFX:BUSY\r\n" : "SFX:OK\r\n";
}

bool audio_command(struct bt_conn *conn, const char *cmd)
{
    char response[24];
    if (!strcmp(cmd, "VOL?") || !strncmp(cmd, "VOL=", 4)) {
        if (cmd[3] == '=') {
            int v = decimal(cmd + 4);
            if (v < 0 || v > 100) {
                bt_nus_send(conn, "VOL:ERR\r\n", 9);
                return true;
            }
            atomic_set(&volume, v);
            if (!v)
                audio_stop();
        }
        int n = snprintf(response, sizeof(response), "VOL:%d\r\n", (int)atomic_get(&volume));
        if (n > 0 && n < sizeof(response))
            bt_nus_send(conn, response, n);
    } else if (!strncmp(cmd, "SFX:", 4)) {
        const char *reply = preview(decimal(cmd + 4));
        bt_nus_send(conn, reply, strlen(reply));
    } else
        return false;
    return true;
}
