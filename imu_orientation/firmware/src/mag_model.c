/* SPDX-License-Identifier: Apache-2.0 */
#include "mag_model.h"
#include "heading_filter.h"
#include <math.h>
#include <stdlib.h>
#include <string.h>

static float squared(const float v[3]) { return v[0] * v[0] + v[1] * v[1] + v[2] * v[2]; }

static float distance2(const float a[3], const float b[3])
{
    float delta[3] = {a[0] - b[0], a[1] - b[1], a[2] - b[2]};
    return squared(delta);
}

bool mag_cal_valid(const struct mag_calibration *c)
{
    if (!c->valid || c->version != MAG_CAL_VERSION)
        return false;
    float offsets[] = {c->offset_x, c->offset_y, c->offset_z};
    float scales[] = {c->scale_x, c->scale_y, c->scale_z};
    for (int i = 0; i < 3; ++i) {
        if (!(fabsf(offsets[i]) <= 8 && scales[i] >= .5f && scales[i] <= 2))
            return false;
    }
    return true;
}

bool mag_motor_valid(const struct mag_motor *m)
{
    if (m->before < 80 || 5U * m->after > 4U * m->before)
        return false;
    for (int i = 0; i < 4; ++i) {
        const int16_t *v = m->effect[i];
        float f[3] = {v[0], v[1], v[2]};
        if (squared(f) > MAG_LIMIT_MG * MAG_LIMIT_MG)
            return false;
    }
    return true;
}

/* Subtract in the raw sensor frame before static scaling. A motor command
 * is only a proxy for current. Do not extrapolate large combined corrections. */
enum mag_adjustment mag_correct(const struct mag_calibration *cal, const struct mag_motor *model, int walk,
                 int turn, float field[3])
{
    if (!cal->valid)
        return MAG_STATIC_ONLY;
    enum mag_adjustment result = MAG_STATIC_ONLY;
    if (model && (walk || turn)) {
        float delta[3];
        for (int i = 0; i < 3; ++i) {
            delta[i] = (abs(walk) * model->effect[walk < 0][i] +
                        abs(turn) * model->effect[2 + (turn < 0)][i]) *
                       .01f;
        }
        if (squared(delta) <= MAG_LIMIT_MG * MAG_LIMIT_MG) {
            for (int i = 0; i < 3; ++i)
                field[i] -= delta[i] * .001f;
            if (squared(delta) > 0.f)
                result = MAG_ADJUSTED;
        } else {
            result = MAG_LIMITED;
        }
    }
    field[0] = (field[0] - cal->offset_x) * cal->scale_x;
    field[1] = (field[1] - cal->offset_y) * cal->scale_y;
    field[2] = (field[2] - cal->offset_z) * cal->scale_z;
    return result;
}

void mag_collect(struct mag_cloud *cloud, const int16_t field[3], const int16_t accel[3])
{
    if (cloud->count >= MAG_SAMPLES)
        return;
    memcpy(cloud->samples[cloud->count++], field, sizeof(cloud->samples[0]));
    float g[3] = {accel[0], accel[1], accel[2]};
    float g2 = squared(g);
    if (g2 < 800 * 800 || g2 > 1200 * 1200)
        return;
    for (int i = 0; i < 3; ++i) {
        if (g[i] * g[i] >= .72f * g2) {
            unsigned face = 2 * i + (g[i] < 0);
            if (cloud->visits[face] < 4)
                cloud->visits[face]++;
            if (cloud->visits[face] == 4)
                cloud->coverage |= 1U << face;
        }
    }
}

/* Keep four extrema on each side so one magnetic spike cannot set the scale. */
static void insert_low(float list[4], float value)
{
    for (int i = 0; i < 4; ++i) {
        if (value < list[i]) {
            float temp = list[i];
            list[i] = value;
            value = temp;
        }
    }
}

enum mag_state mag_evaluate(const struct mag_cloud *cloud, struct mag_calibration *cal,
                            uint16_t *before, uint16_t *after)
{
    if (cloud->count != MAG_SAMPLES || cloud->coverage != 0x3f)
        return MAG_COVERAGE;
    float low[3], high[3];
    for (int i = 0; i < 3; ++i) {
        float lo[4] = {100, 100, 100, 100}, hi[4] = {100, 100, 100, 100};
        for (int k = 0; k < MAG_SAMPLES; ++k) {
            float x = .001f * cloud->samples[k][i];
            insert_low(lo, x);
            insert_low(hi, -x);
        }
        low[i] = lo[3];
        high[i] = -hi[3];
    }
    struct mag_calibration next;
    if (!mag_fit(&next, low, high) || !mag_cal_valid(&next))
        return MAG_SHAPE;
    float sum[2] = {0}, sum2[2] = {0};
    unsigned octants[8] = {0};
    for (int k = 0; k < MAG_SAMPLES; ++k) {
        const int16_t *m = cloud->samples[k];
        float v[] = {.001f * m[0], .001f * m[1], .001f * m[2]};
        for (int stage = 0; stage < 2; ++stage) {
            if (stage)
                mag_correct(&next, NULL, 0, 0, v);
            float r = sqrtf(squared(v));
            sum[stage] += r;
            sum2[stage] += r * r;
        }
        octants[(v[0] > 0) | ((v[1] > 0) << 1) | ((v[2] > 0) << 2)]++;
    }
    for (int i = 0; i < 8; ++i)
        if (octants[i] < 3)
            return MAG_COVERAGE;
    /* Coefficient of variation in tenths of a percent. */
    uint16_t cv[2];
    for (int i = 0; i < 2; ++i) {
        float variance = sum2[i] * MAG_SAMPLES / (sum[i] * sum[i]) - 1;
        cv[i] = (uint16_t)(1000 * sqrtf(fmaxf(0, variance)) + .5f);
    }
    *before = cv[0];
    *after = cv[1];
    if (cv[1] > 120 || cv[1] > cv[0] + 15)
        return MAG_SHAPE;
    *cal = next;
    return MAG_SAVED;
}

/* Use disjoint sample sets in the low-duty test. The high-duty fit stays
 * frozen. Never use the final score to choose coefficients or drop directions.
 * A direction with less than 0.1 uT improvement gets no correction. Its error
 * still contributes to both sides of the global quality check. */
static void score_direction(struct mag_trial *t, unsigned dir, const float end[3],
                            const float select_end[3])
{
    float raw[3], residual[3], check[3];
    for (unsigned i = 0; i < 3; i++) {
        raw[i] = t->select_on[i] - .5f * (t->select_rest[i] + select_end[i]);
        residual[i] = raw[i] - t->select_pwm * t->model.effect[dir][i];
        /* The two interleaved groups each contain exactly four samples. */
        check[i] = 2.f * t->on[i] - t->rest[i] - end[i] - raw[i];
    }
    if (sqrtf(squared(raw)) - sqrtf(squared(residual)) < 1.f)
        memset(t->model.effect[dir], 0, sizeof(t->model.effect[dir]));
    float check_pwm = 2.f * t->pwm - t->select_pwm;
    for (unsigned i = 0; i < 3; i++)
        residual[i] = check[i] - check_pwm * t->model.effect[dir][i];
    float e0 = squared(check), e1 = squared(residual);
    if (sqrtf(e1) > sqrtf(e0) + 3.f)
        t->worse = true;
    t->error0 += e0;
    t->error1 += e1;
}

/* An effect is committed only at the end of its closing rest window.
 * Rewind to that direction's start without re-applying any earlier result,
 * especially the held-out errors accumulated during verification. */
static enum mag_state retry_direction(struct mag_trial *t, enum mag_retry reason)
{
    if (t->retry < MAG_REST_FIELD && t->step)
        t->step -= (t->step & 1) ? 1 : 2;
    t->retry = reason;
    t->count = 0;
    t->baseline_seen = false;
    return MAG_TRAIN;
}

/* Manual bench run: rest, forward, rest, back, rest, right, rest, left,
 * rest. Repeat with lower duty for independent verification. No motor writes. */
enum mag_state mag_trial_feed(struct mag_trial *t, const int16_t field[3], const int16_t accel[3],
                              int walk, int turn)
{
    if (t->step >= MAG_WINDOWS)
        return MAG_REJECTED;
    bool active = t->step & 1;
    unsigned dir = ((t->step ? t->step - 1 : 0) / 2) % 4;
    int duty = dir < 2 ? walk : turn;
    int other = dir < 2 ? turn : walk;
    int pct = (dir & 1) ? -duty : duty;
    bool in_range = t->step < 9 ? (pct >= 75 && pct <= 100) : (pct >= 40 && pct <= 65);
    if (other || (active ? !in_range : duty != 0)) {
        t->baseline_seen = false;
        t->count = 0;
        return MAG_TRAIN;
    }
    if (!t->count) {
        memset(t->acc_sum, 0, sizeof(t->acc_sum));
        memset(t->mag_sum, 0, sizeof(t->mag_sum));
        memset(t->select_sum, 0, sizeof(t->select_sum));
        t->select_duty = 0;
        t->pwm_sum = 0;
    }
    /* Discard the first 200 ms to let the motor and field settle. */
    if (++t->count <= MAG_SETTLE)
        return MAG_TRAIN;
    for (int i = 0; i < 3; ++i) {
        t->acc_sum[i] += accel[i];
        t->mag_sum[i] += field[i];
    }
    if ((t->count - MAG_SETTLE) & 1U) {
        for (int i = 0; i < 3; ++i)
            t->select_sum[i] += field[i];
        t->select_duty += pct;
    }
    t->pwm_sum += pct;
    if (t->count < MAG_WINDOW)
        return MAG_TRAIN;
    float n = MAG_WINDOW - MAG_SETTLE;
    _Static_assert((MAG_WINDOW - MAG_SETTLE) % 2 == 0, "unequal validation groups");
    float a[3], v[3], choice[3];
    for (int i = 0; i < 3; ++i) {
        a[i] = t->acc_sum[i] / n;
        v[i] = t->mag_sum[i] / n;
        choice[i] = 2.f * t->select_sum[i] / n;
    }
    float g2 = squared(a);
    if (g2 < 850 * 850 || g2 > 1150 * 1150)
        return retry_direction(t, MAG_REST_TILT);
    if (t->retry >= MAG_REST_FIELD) {
        /* Require two matching, independent motor-off windows. The old
         * motor-on samples must never be paired with the new reference. */
        bool stable = t->baseline_seen && distance2(a, t->reference) <= 90 * 90 &&
                      distance2(v, t->rest) <= 15 * 15;
        memcpy(t->reference, a, sizeof(a));
        memcpy(t->rest, v, sizeof(v));
        memcpy(t->select_rest, choice, sizeof(choice));
        t->baseline_seen = true;
        t->count = 0;
        if (stable) {
            t->step++;
            t->retry = MAG_NORMAL;
            t->baseline_seen = false;
        }
        return MAG_TRAIN;
    }
    if (t->step == 0)
        memcpy(t->reference, a, sizeof(a));
    /* The running motor vibrates along gravity. Check tilt independently
     * of the average magnitude, then verify the full vector at rest. */
    if (active) {
        float inv_ref = 1000.f / sqrtf(squared(t->reference));
        float inv_a = 1000.f / sqrtf(g2), delta[3];
        for (int i = 0; i < 3; i++)
            delta[i] = a[i] * inv_a - t->reference[i] * inv_ref;
        /* A gross change (e.g. picking up or flipping the robot) still
         * ends the run. Smaller disturbances only invalidate this pair. */
        if (squared(delta) > 600 * 600)
            return MAG_MOVED;
        if (squared(delta) > 90 * 90)
            return retry_direction(t, MAG_REST_TILT);
    } else if (distance2(a, t->reference) > 90 * 90) {
        if (distance2(a, t->reference) > 600 * 600)
            return MAG_MOVED;
        return retry_direction(t, MAG_REST_TILT);
    }
    if (active) {
        memcpy(t->on, v, sizeof(v));
        t->pwm = t->pwm_sum / (100 * n);
        memcpy(t->select_on, choice, sizeof(choice));
        t->select_pwm = t->select_duty / (50 * n);
    } else {
        if (t->step > 0) {
            /* A motor can still be settling after the first 600 ms.
             * Retry one complete stationary window, always against the
             * original baseline. Never fit a disturbed reference. */
            float drift2 = distance2(t->rest, v);
            if (drift2 > 15 * 15) {
                if (t->retry == MAG_SETTLING || drift2 > 30 * 30)
                    return retry_direction(t, MAG_REST_FIELD);
                t->retry = MAG_SETTLING;
                t->count = 0;
                return MAG_TRAIN;
            }
            t->retry = MAG_NORMAL;
            if (t->step <= 8) {
                for (int i = 0; i < 3; ++i) {
                    float diff = t->on[i] - .5f * (t->rest[i] + v[i]);
                    float coeff = diff / t->pwm;
                    if (fabsf(coeff) > MAG_LIMIT_MG)
                        return MAG_REJECTED;
                    t->model.effect[dir][i] = (int16_t)lroundf(coeff);
                }
            } else {
                score_direction(t, dir, v, choice);
            }
        }
        memcpy(t->rest, v, sizeof(v));
        memcpy(t->select_rest, choice, sizeof(choice));
    }
    t->count = 0;
    if (++t->step < MAG_WINDOWS)
        return MAG_TRAIN;
    t->model.before = (uint16_t)fminf(65535, 5 * sqrtf(t->error0) + .5f);
    t->model.after = (uint16_t)fminf(65535, 5 * sqrtf(t->error1) + .5f);
    return !t->worse && mag_motor_valid(&t->model) ? MAG_READY : MAG_REJECTED;
}
