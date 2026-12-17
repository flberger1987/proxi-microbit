/* SPDX-License-Identifier: Apache-2.0 */
#ifndef HEADING_FILTER_H
#define HEADING_FILTER_H
#include <stdbool.h>
#include <stdint.h>
#include "orientation.h"

struct heading_filter {
    float theta, omega;          /* degrees, degrees/s, positive counterclockwise */
    float p00, p01, p11;         /* symmetric covariance */
    float gx, gy, gz, field;
    float observation; /* Last accepted compass measurement, independent of motor prediction. */
    uint32_t last_ms;
    bool initialized;
};

/* Process noise per second and observation variance, tuned in tools/sensor_model.py. */
struct heading_tuning { float q_angle, q_rate, r_angle, tau; };
extern const struct heading_tuning heading_defaults;

/* Acceleration in m/s², calibrated field in gauss, signed turn command in percent.
 * False means no usable heading observation (do not mark data fresh). */
bool heading_step(struct heading_filter *f, const struct heading_tuning *tuning,
                  uint32_t ms, float motor, const float acc[3], const float mag[3]);
bool mag_fit(struct mag_calibration *cal, const float low[3], const float high[3]);
#endif
