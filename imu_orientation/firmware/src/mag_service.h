/* SPDX-License-Identifier: Apache-2.0 */
#ifndef MAG_SERVICE_H
#define MAG_SERVICE_H
#include <stdbool.h>
#include <stdint.h>
struct bt_conn;
void mag_service_start(void);
uint16_t mag_fft_values(const float mag[3], int walk, int turn, int16_t out[3], uint8_t *flags);
void mag_service_invalid(void);
void mag_service_tick(void);
bool mag_service_sample(float field[3], const int16_t gravity_mg[3]);
bool mag_service_command(struct bt_conn *conn, const char *cmd);
void mag_service_stream(void);
bool mag_training(void);
bool mag_bench_begin(void);
void mag_bench_cancel(void);
bool mag_bench_target(int *direction, int *pwm);
#endif
