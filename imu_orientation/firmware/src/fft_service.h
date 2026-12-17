/* SPDX-License-Identifier: Apache-2.0 */
#ifndef FFT_SERVICE_H
#define FFT_SERVICE_H
#include <stdint.h>
#include <stdbool.h>
struct bt_conn;
bool fft_command(struct bt_conn *conn, const char *cmd);
void fft_stream(void);
bool fft_acquiring(void);
bool fft_busy(void);
bool fft_bench_target(int id, int *direction, int *pwm);
void fft_abort(unsigned reason);
void fft_sample(uint32_t us, const float mag[3], const int16_t acc[3], bool overrun);
#endif
