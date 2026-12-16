/* SPDX-License-Identifier: Apache-2.0 */
/* FFT requests are passive. Only a separate bench session can drive motors. */
#include "fft_service.h"
#include "mag_fft.h"
#include "mag_service.h"
#include "motor_driver.h"
#include "robot_state.h"
#include "smp_bt.h"
#include "sensors.h"
#include "audio.h"
#include <zephyr/kernel.h>
#include <zephyr/bluetooth/services/nus.h>
#include <zephyr/sys/crc.h>
#include <math.h>
#include <stddef.h>
#include <string.h>

struct __packed status_frame {
    uint8_t magic, version;
    uint16_t id;
    uint8_t scene, direction, phase, reason;
    uint16_t count;
    uint32_t span_us;
    uint16_t raw_bin, used_bin;
    float raw_rms, used_rms, raw_peak, used_peak;
    uint8_t target, flags;
};
struct __packed data_frame {
    uint8_t magic, version;
    uint16_t id, index;
    struct fft_point point;
    uint16_t profile;
    uint32_t crc;
};
BUILD_ASSERT(sizeof(struct status_frame) == 36);
BUILD_ASSERT(sizeof(struct data_frame) == 36);

static struct fft_capture capture;
static struct status_frame status = {.magic = 0xb1, .version = 1};
static struct k_spinlock lock;
static uint32_t started;
static uint16_t send_pos = FFT_N, profile;
static atomic_t phase;
static atomic_t status_due;

bool fft_acquiring(void)
{
    int p = atomic_get(&phase);
    return p == FFT_ARMED || p == FFT_RECORDING;
}

bool fft_busy(void) { return fft_acquiring() || atomic_get(&phase) == FFT_COMPUTE; }

bool fft_bench_target(int id, int *direction, int *pwm)
{
    k_spinlock_key_t key = k_spin_lock(&lock);
    bool valid = fft_acquiring() && status.id == id && capture.scene != 0;
    *direction = capture.direction;
    *pwm = capture.target;
    k_spin_unlock(&lock, key);
    return valid;
}

static void publish(void)
{
    status.phase = capture.phase;
    status.count = capture.count;
    status.reason = capture.reason;
    atomic_set(&phase, capture.phase);
    atomic_set(&status_due, 1);
}

void fft_abort(unsigned reason)
{
    k_spinlock_key_t key = k_spin_lock(&lock);
    if (fft_acquiring()) {
        capture.phase = FFT_FAILED;
        capture.reason = reason;
        publish();
    }
    send_pos = FFT_N;
    k_spin_unlock(&lock, key);
}

static int digits(const char *s, int n)
{
    int v = 0;
    while (n--) {
        if (*s < '0' || *s > '9')
            return -1;
        v = v * 10 + (*s++ - '0');
    }
    return v;
}

bool fft_command(struct bt_conn *conn, const char *cmd)
{
    if (strncmp(cmd, "FFT", 3))
        return false;
    bool ok = false;
    if (!strcmp(cmd, "FFT?")) {
        atomic_set(&status_due, 1);
        return true;
    }
    if (!strcmp(cmd, "FFTX")) {
        fft_abort(FFT_CANCEL);
        atomic_set(&status_due, 1);
        return true;
    }
    /* FFT:sd:ppp:iiii  scene, direction, duty and transfer ID */
    if (strlen(cmd) == 15 && !strncmp(cmd, "FFT:", 4) && cmd[6] == ':' && cmd[10] == ':') {
        int scene = digits(cmd + 4, 1), dir = digits(cmd + 5, 1), pwm = digits(cmd + 7, 3),
            id = digits(cmd + 11, 4);
        enum robot_state mode = robot_get_state();
        if (scene >= 0 && scene <= 2 && dir >= 0 && dir <= 3 && pwm >= 45 && pwm <= 100 && id > 0 &&
            (mode == ROBOT_STATE_CONNECTED || (!scene && mode == ROBOT_STATE_IDLE)) &&
            !mag_training() && !sensors_is_calibrating() && sensors_get_thread_id()) {
            k_spinlock_key_t key = k_spin_lock(&lock);
            if (!fft_busy() && send_pos == FFT_N) {
                status = (struct status_frame){.magic = 0xb1,
                                               .version = 1,
                                               .id = id,
                                               .target = pwm,
                                               .scene = scene,
                                               .direction = dir};
                capture.scene = scene;
                capture.direction = dir;
                capture.target = pwm;
                capture.count = capture.stable = capture.reason = 0;
                capture.phase = FFT_ARMED;
                started = k_uptime_get_32();
                publish();
                ok = true;
            }
            k_spin_unlock(&lock, key);
        }
    } else if (strlen(cmd) == 13 && !strncmp(cmd, "FFTG:", 5) && cmd[9] == ':') {
        int id = digits(cmd + 5, 4), pos = digits(cmd + 10, 3);
        k_spinlock_key_t key = k_spin_lock(&lock);
        if (capture.phase == FFT_DONE && id == status.id && pos >= 0 && pos < FFT_N) {
            send_pos = pos;
            ok = true;
        }
        k_spin_unlock(&lock, key);
    }
    if (ok && cmd[3] == ':')
        audio_stop();
    if (!ok)
        bt_nus_send(conn, "FFT:BUSY\r\n", 10);
    return true;
}

void fft_sample(uint32_t us, const float mag[3], const int16_t acc[3], bool overrun)
{
    if (!smp_bt_is_connected()) {
        fft_abort(FFT_LINK);
        return;
    }
    enum robot_state mode = robot_get_state();
    if (mag_training() || sensors_is_calibrating() ||
        (mode != ROBOT_STATE_CONNECTED && mode != ROBOT_STATE_IDLE)) {
        fft_abort(FFT_CONFLICT);
        return;
    }
    struct fft_point p = {.us = us};
    motor_get_duty(&p.walk, &p.turn);
    uint8_t f;
    uint16_t sig = mag_fft_values(mag, p.walk, p.turn, p.used, &f);
    for (int i = 0; i < 3; i++) {
        p.raw[i] = (int16_t)lroundf(1000 * mag[i]);
        p.acc[i] = acc[i];
    }
    k_spinlock_key_t key = k_spin_lock(&lock);
    if (fft_acquiring()) {
        uint8_t old = capture.phase;
        if (k_uptime_get_32() - started > 30000 ||
            (capture.scene && mode != ROBOT_STATE_CONNECTED) ||
            (old == FFT_RECORDING && (sig != profile || f != status.flags))) {
            capture.phase = FFT_FAILED;
            capture.reason = (k_uptime_get_32() - started > 30000) ? FFT_TIMEOUT : FFT_CONFLICT;
        } else {
            if (old == FFT_ARMED) {
                profile = sig;
                status.flags = f;
            }
            fft_collect(&capture, &p, overrun);
        }
        if (capture.phase != old || (capture.count && capture.count % 25 == 0))
            publish();
    }
    k_spin_unlock(&lock, key);
}

void fft_stream(void)
{
    if (atomic_get(&phase) == FFT_COMPUTE) {
        struct fft_result raw, used;
        fft_analyze(capture.data, false, &raw);
        fft_analyze(capture.data, true, &used);
        k_spinlock_key_t key = k_spin_lock(&lock);
        status.raw_rms = raw.rms;
        status.raw_peak = raw.peak;
        status.raw_bin = raw.bin;
        status.used_rms = used.rms;
        status.used_peak = used.peak;
        status.used_bin = used.bin;
        status.span_us = capture.data[FFT_N - 1].us;
        capture.phase = FFT_DONE;
        publish();
        k_spin_unlock(&lock, key);
    }
    if (!smp_bt_is_connected())
        return;
    if (atomic_cas(&status_due, 1, 0)) {
        k_spinlock_key_t key = k_spin_lock(&lock);
        struct status_frame s = status;
        k_spin_unlock(&lock, key);
        if (bt_nus_send(NULL, (const uint8_t *)&s, sizeof(s)))
            atomic_set(&status_due, 1);
    }
    for (int i = 0; i < 8; i++) {
        struct data_frame packet = {.magic = 0xb2, .version = 1};
        k_spinlock_key_t key = k_spin_lock(&lock);
        if (send_pos >= FFT_N || capture.phase != FFT_DONE) {
            k_spin_unlock(&lock, key);
            break;
        }
        packet.id = status.id;
        packet.index = send_pos;
        packet.profile = profile;
        packet.point = capture.data[send_pos];
        k_spin_unlock(&lock, key);
        packet.crc = crc32_ieee((const uint8_t *)&packet, offsetof(struct data_frame, crc));
        if (bt_nus_send(NULL, (const uint8_t *)&packet, sizeof(packet)))
            break;
        key = k_spin_lock(&lock);
        if (status.id == packet.id && send_pos == packet.index)
            ++send_pos;
        k_spin_unlock(&lock, key);
    }
}
