/* SPDX-License-Identifier: Apache-2.0 */
/* Replay the embedded sampler API, command parser and packet transport. */
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <stdint.h>
#include <string.h>
#include "robot_state.h"
#include "sound_bank.h"
#define __packed __attribute__((packed))
#define BUILD_ASSERT(x) _Static_assert(x, #x)
typedef int atomic_t;
typedef int k_spinlock_key_t;
typedef void *k_tid_t;
struct k_spinlock {
    int unused;
};
struct bt_conn {
    int unused;
};
#define atomic_get(x) (*(x))
#define atomic_set(x, v) (*(x) = (v))
#define atomic_cas(x, a, b) (*(x) == (a) && (*(x) = (b), true))
#define k_spin_lock(x) ((void)(x), 0)
#define k_spin_unlock(x, y) ((void)(x), (void)(y))
static uint32_t clock_ms;
static int8_t drive, rotation;
static unsigned sends, stops;
static bool link = true;
static uint8_t bytes[64];
static uint32_t k_uptime_get_32(void) { return clock_ms; }
k_tid_t sensors_get_thread_id(void) { return &drive; }
enum robot_state robot_get_state(void) { return ROBOT_STATE_CONNECTED; }
bool smp_bt_is_connected(void) { return link; }
bool mag_training(void) { return false; }
bool sensors_is_calibrating(void) { return false; }
void motor_get_duty(int8_t *walk, int8_t *turn)
{
    *walk = drive;
    *turn = rotation;
}
void audio_stop(void) { ++stops; }
uint16_t mag_fft_values(const float mag[3], int w, int t, int16_t out[3], uint8_t *f)
{
    (void)w;
    (void)t;
    *f = 3;
    for (int i = 0; i < 3; i++)
        out[i] = lroundf(500 * mag[i]);
    return 17;
}
static uint32_t crc32_ieee(const uint8_t *p, size_t n)
{
    uint32_t crc = 0xffffffff;
    while (n--) {
        crc ^= *p++;
        for (int i = 0; i < 8; i++)
            crc = (crc >> 1) ^ ((crc & 1) ? 0xedb88320U : 0);
    }
    return ~crc;
}
static int bt_nus_send(struct bt_conn *c, const void *p, size_t n)
{
    (void)c;
    assert(n <= sizeof(bytes));
    memcpy(bytes, p, n);
    if (bytes[0] == 0xb2)
        ++sends;
    return 0;
}
#include "../imu_orientation/firmware/src/fft_service.c"
static void feed(int i, bool lost)
{
    float angle = 6.28318530718f * 32 * i / FFT_N;
    float m[3] = {.22f + .03f * cosf(angle), .04f + .04f * sinf(angle), .4f};
    int16_t a[] = {1, 2, 1000};
    clock_ms += 10;
    fft_sample(clock_ms * 1000, m, a, lost);
}
static void arm(void)
{
    assert(fft_command(NULL, "FFT:10:060:1234"));
    assert(fft_acquiring());
    drive = 60;
    for (int i = 0; i < 50; i++)
        feed(i, false);
    assert(phase == FFT_RECORDING);
}

int main(void)
{
    assert(!fft_command(NULL, "CAL"));
    fft_command(NULL, "FFT:39:999:0000");
    assert(!fft_busy());
    clock_ms = 4294000; /* microsecond timer rolls over during the block */
    arm();
    for (int i = 0; i < FFT_N; i++)
        feed(i, false);
    assert(stops == 1 && phase == FFT_COMPUTE);
    fft_stream();
    assert(phase == FFT_DONE && status.count == 512 && status.span_us == 5110000);
    assert(status.raw_bin == 32 && status.used_bin == 32);
    assert(fabsf(status.raw_peak - 5) < .05f && fabsf(status.used_peak - 2.5f) < .05f);
    assert(fabsf(status.raw_rms - 3.53553f) < .05f);
    assert(fft_command(NULL, "FFTG:1234:000"));
    for (int i = 0; i < 64; i++)
        fft_stream();
    assert(sends == FFT_N && send_pos == FFT_N);
    struct data_frame packet;
    memcpy(&packet, bytes, 36);
    assert(packet.index == 511 && packet.profile == 17 && packet.crc == crc32_ieee(bytes, 32));
    fft_command(NULL, "FFTG:1234:510");
    fft_stream();
    assert(sends == FFT_N + 2);
    arm();
    feed(0, true);
    assert(phase == FFT_FAILED && capture.reason == FFT_OVERRUN);
    arm();
    feed(0, false);
    clock_ms += 15;
    feed(1, false);
    assert(capture.reason == FFT_GAP);
    arm();
    drive = -60;
    feed(0, false);
    assert(capture.reason == FFT_DRIVE);
    arm();
    fft_command(NULL, "FFTX");
    assert(capture.reason == FFT_CANCEL);
    arm();
    link = false;
    feed(0, false);
    assert(capture.reason == FFT_LINK);
    link = true;
    fft_command(NULL, "FFT:00:060:1234");
    clock_ms += 30001;
    feed(0, false);
    assert(capture.reason == FFT_TIMEOUT);
    memset(&capture, 0, sizeof(capture));
    struct fft_result zero;
    fft_analyze(capture.data, false, &zero);
    assert(zero.rms == 0 && zero.peak == 0 && zero.bin == 0);
    for (unsigned ev = 1; ev < SOUND_COUNT; ev++) {
        unsigned n = 0;
        uint16_t hz, duty, quiet, lower;
        while (sound_frame(ev, n, 100, &hz, &duty)) {
            assert(hz <= 3000 && duty <= 500 && n < 300);
            assert(sound_frame(ev, n, 0, &quiet, &lower) && quiet == 0 && lower == 0);
            assert(sound_frame(ev, n, 50, &quiet, &lower) && lower <= duty);
            n++;
        }
        assert(n > 0);
    }
    puts("PASS: firmware FFT, known tones, clock wrap, dropped samples, motor states, transfer, 11 "
         "sounds");
}
