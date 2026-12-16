/* SPDX-License-Identifier: Apache-2.0 */
#ifndef MAG_FFT_H
#define MAG_FFT_H
#include <stdbool.h>
#include <stdint.h>
#define FFT_N 512
#define FFT_BINS (FFT_N / 2 + 1)

struct fft_point {
    uint32_t us;
    int16_t raw[3], used[3], acc[3]; /* mG, mG, mg */
    int8_t walk, turn;               /* signed PWM after dead zone */
};
struct fft_result {
    float rms, peak; /* vector AC RMS and coherent single-sided peak, µT */
    uint16_t bin;
};
enum fft_phase { FFT_IDLE, FFT_ARMED, FFT_RECORDING, FFT_COMPUTE, FFT_DONE, FFT_FAILED };
enum fft_reason {
    FFT_OK,
    FFT_CANCEL,
    FFT_TIMEOUT,
    FFT_OVERRUN,
    FFT_GAP,
    FFT_SENSOR,
    FFT_DRIVE,
    FFT_LINK,
    FFT_CONFLICT,
    FFT_RATE
};

struct fft_capture {
    struct fft_point data[FFT_N];
    uint32_t start;
    uint16_t count, stable;
    uint8_t phase, reason, scene, direction, target;
};
void fft_collect(struct fft_capture *c, const struct fft_point *p, bool overrun);
void fft_analyze(const struct fft_point *points, bool corrected, struct fft_result *result);
#endif
