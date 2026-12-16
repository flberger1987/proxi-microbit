/* SPDX-License-Identifier: Apache-2.0 */
#ifndef PROXI_BENCH_H
#define PROXI_BENCH_H
#include <stdbool.h>
struct bt_conn;
bool bench_command(struct bt_conn *conn, const char *cmd);
void bench_tick(void);
void bench_cancel(void);
bool bench_active(void);
bool robot_bench_ready(void);
#endif
