/* SPDX-License-Identifier: Apache-2.0
 * On-device test sequences. No general drive or steering command over NUS.
 * A request needs a neutral, connected pad, an explicit start and continuing
 * acknowledgements for the same run. A heartbeat never starts a sequence.
 */
#include "dance.h"
#include "bench.h"
#include "autonomous_nav.h"
#include "ble_output.h"
#include "fft_service.h"
#include "mag_fft.h"
#include "mag_service.h"
#include "motor_driver.h"
#include "robot_state.h"
#include "smp_bt.h"
#include "yaw_controller.h"
#include <zephyr/kernel.h>
#include <zephyr/bluetooth/services/nus.h>
#include <string.h>

static K_MUTEX_DEFINE(guard);
static atomic_t run;
static bool spectrum, acknowledged, started;
static uint32_t since, renewed, moving_since;
static int last_dir;

bool bench_active(void) { return atomic_get(&run) != 0; }

static void finish(bool interrupted)
{
    motor_emergency_stop();
    if (interrupted) {
        if (spectrum)
            fft_abort(FFT_CANCEL);
        else
            mag_bench_cancel();
    }
    if (robot_is_controller_connected())
        yaw_controller_enable(true);
    atomic_clear(&run);
}

void bench_cancel(void)
{
    k_mutex_lock(&guard, K_FOREVER);
    if (bench_active())
        finish(true);
    k_mutex_unlock(&guard);
}

static int number(const char *s)
{
    int id = 0;
    for (int i = 0; i < 4; i++) {
        if (s[i] < '0' || s[i] > '9')
            return 0;
        id = id * 10 + s[i] - '0';
    }
    return id;
}

static bool ready(void)
{
    return !dance_active() && smp_bt_is_connected() && ble_output_is_enabled() && robot_bench_ready() &&
           motor_is_active() && !autonav_is_enabled() && robot_get_state() == ROBOT_STATE_CONNECTED;
}

bool bench_command(struct bt_conn *conn, const char *cmd)
{
    if (!strcmp(cmd, "BENCH?")) {
        bt_nus_send(conn, "BENCH:1\r\n", 9);
        return true;
    }
    if (strncmp(cmd, "BENCH:", 6))
        return false;
    size_t n = strlen(cmd);
    bool keep = n == 12 && !strncmp(cmd + 6, "K:", 2);
    bool mag = n == 12 && !strncmp(cmd + 6, "M:", 2);
    bool fft = n == 21 && !strncmp(cmd + 6, "FFT:", 4) &&
               (cmd[10] == '1' || cmd[10] == '2');
    int id = number(cmd + n - 4);
    k_mutex_lock(&guard, K_FOREVER);
    uint32_t now = k_uptime_get_32();
    if (keep) {
        if (id && id == atomic_get(&run) && now - renewed < 800U) {
            acknowledged = true;
            renewed = now;
        }
        k_mutex_unlock(&guard);
        return true;
    }
    int8_t walk, turn;
    motor_get_duty(&walk, &turn);
    bool ok = false;
    if (id && (mag || fft) && !bench_active() && !walk && !turn && ready() && !fft_busy() &&
        !mag_training()) {
        spectrum = fft;
        acknowledged = started = false;
        renewed = since = now;
        last_dir = -1;
        atomic_set(&run, id);
        motor_emergency_stop();
        yaw_controller_enable(false);
        if (mag)
            ok = mag_bench_begin();
        else {
            fft_command(conn, cmd + 6);
            int direction, pwm;
            ok = fft_bench_target(id, &direction, &pwm);
        }
        if (!ok)
            finish(false);
    }
    k_mutex_unlock(&guard);
    if (!ok)
        bt_nus_send(conn, "BENCH:BUSY\r\n", 12);
    return true;
}

/* The main thread ticks every 50 ms. The motor driver independently stops
 * stale motion after 750 ms even if the bench thread stops making progress. */
void bench_tick(void)
{
    if (!bench_active())
        return;
    k_mutex_lock(&guard, K_FOREVER);
    int id = atomic_get(&run);
    if (!id)
        goto done;
    uint32_t now = k_uptime_get_32();
    int dir = -1, pwm = 0;
    if (!ready() || now - renewed >= 800U || now - since > (spectrum ? 8000U : 45000U)) {
        finish(true);
        goto done;
    }
    bool measuring = spectrum ? fft_bench_target(id, &dir, &pwm) : mag_bench_target(&dir, &pwm);
    if (!measuring) {
        if (started || now - since > 500U)
            finish(!started);
        goto done;
    }
    started = true;
    if (!acknowledged)
        goto done;
    if (!pwm) {
        if (last_dir >= 0)
            motor_emergency_stop();
        last_dir = -1;
        goto done;
    }
    if (last_dir < 0)
        moving_since = now;
    if ((last_dir >= 0 && last_dir != dir) || dir < 0 || dir > 3 || pwm < 45 || pwm > 100 ||
        now - moving_since > (spectrum ? 7000U : 1400U)) {
        finish(true);
        goto done;
    }
    last_dir = dir;
    int speed = ((pwm - 20) * 5 + 3) / 4;
    if (dir & 1)
        speed = -speed;
    struct motor_cmd motor = {.linear = dir < 2 ? speed : 0, .angular = dir < 2 ? 0 : speed};
    if (motor_submit(&motor))
        finish(true);
done:
    k_mutex_unlock(&guard);
}
