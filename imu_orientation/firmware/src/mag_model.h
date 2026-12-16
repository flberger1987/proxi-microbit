/* SPDX-License-Identifier: Apache-2.0 */
#ifndef MAG_MODEL_H
#define MAG_MODEL_H
#include "orientation.h"

#define MAG_SAMPLES 600
#define MAG_WINDOW 12 /* 600 ms, shorter than the 750 ms stale-drive limit */
#define MAG_SETTLE 4
#define MAG_WINDOWS 17
#define MAG_DIRECTIONS 4
#define MAG_LIMIT_MG 200

enum mag_state {
    MAG_IDLE,
    MAG_CAL,
    MAG_SAVED,
    MAG_COVERAGE,
    MAG_SHAPE,
    MAG_FLASH,
    MAG_TIMEOUT,
    MAG_CANCELLED,
    MAG_TRAIN,
    MAG_READY,
    MAG_REJECTED,
    MAG_APPLIED,
    MAG_MOVED,
    MAG_INTERRUPTED,
    MAG_SENSOR_ERROR,
    MAG_DISABLED,
    MAG_BUSY
};

struct mag_cloud {
    int16_t samples[MAG_SAMPLES][3]; /* milligauss, transformed sensor axes */
    uint16_t count;
    uint8_t visits[6], coverage;
};

struct mag_motor {
    /* mG per full-scale effective duty, forward/backward/right/left */
    int16_t effect[MAG_DIRECTIONS][3];
    uint16_t before, after; /* held-out vector RMSE, tenths of a mG */
};

/* Encoded in bits 6..7 of the six-face coverage byte only during training. */
enum mag_retry { MAG_NORMAL, MAG_SETTLING, MAG_REST_FIELD, MAG_REST_TILT };

struct mag_trial {
    struct mag_motor model;
    unsigned step, count;
    float acc_sum[3], mag_sum[3], pwm_sum;
    float reference[3], rest[3], on[3], pwm;
    /* Odd settled samples select the direction. Even ones score it. */
    float select_sum[3], select_rest[3], select_on[3], select_duty, select_pwm;
    float error0, error1;
    enum mag_retry retry;
    bool worse, baseline_seen;
};

void mag_collect(struct mag_cloud *cloud, const int16_t field[3], const int16_t accel[3]);
enum mag_state mag_evaluate(const struct mag_cloud *cloud, struct mag_calibration *cal,
                            uint16_t *before, uint16_t *after);
enum mag_state mag_trial_feed(struct mag_trial *trial, const int16_t field[3],
                              const int16_t accel[3], int walk, int turn);
bool mag_motor_valid(const struct mag_motor *model);
bool mag_cal_valid(const struct mag_calibration *cal);
enum mag_adjustment { MAG_STATIC_ONLY, MAG_ADJUSTED, MAG_LIMITED };
enum mag_adjustment mag_correct(const struct mag_calibration *cal, const struct mag_motor *model, int walk,
                 int turn, float field[3]);
#endif
