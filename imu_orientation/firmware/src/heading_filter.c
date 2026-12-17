/* SPDX-License-Identifier: Apache-2.0 */
#include "heading_filter.h"
#include "mahony_filter.h"
#include <math.h>

const struct heading_tuning heading_defaults = { 0.1f, 120.0f, 16.0f, 1.0f };

static float wrap(float x)
{
    /* Tiny negative values can round to exactly 360 after addition. */
    if (x < 0.0f) x += 360.0f;
    if (x >= 360.0f) x -= 360.0f;
    return x;
}

static float norm(const float v[3])
{
    return sqrtf(v[0]*v[0] + v[1]*v[1] + v[2]*v[2]);
}

bool mag_fit(struct mag_calibration *cal, const float low[3], const float high[3])
{
    float span[3], mean = 0;
    for (int i = 0; i < 3; i++) {
        span[i] = high[i] - low[i];
        if (!isfinite(span[i]) || span[i] < 0.18f) return false;
        mean += span[i] / 3.0f;
    }
    for (int i = 0; i < 3; i++) {
        if (span[i] < mean * 0.55f || span[i] > mean * 1.6f) return false;
    }
    *cal = (struct mag_calibration){
        .offset_x = (high[0] + low[0]) * 0.5f,
        .offset_y = (high[1] + low[1]) * 0.5f,
        .offset_z = (high[2] + low[2]) * 0.5f,
        .scale_x = mean / span[0], .scale_y = mean / span[1], .scale_z = mean / span[2],
        .version = MAG_CAL_VERSION, .valid = true,
    };
    return true;
}

bool heading_step(struct heading_filter *f, const struct heading_tuning *q,
                  uint32_t ms, float motor, const float acc[3], const float mag[3])
{
    float dt = (ms - f->last_ms) * 0.001f;
    f->last_ms = ms;
    if (dt > 0.30f) *f = (struct heading_filter){ .last_ms = ms };
    float a = norm(acc), m = norm(mag);
    /* Ignore shocks and free fall when learning the slow gravity reference. */
    if (a >= 0.8f * 9.80665f && a <= 1.2f * 9.80665f) {
        float alpha = f->initialized ? dt / (1.9f + dt) : 1.0f;
        f->gx += alpha * (acc[0] / a - f->gx);
        f->gy += alpha * (acc[1] / a - f->gy);
        f->gz += alpha * (acc[2] / a - f->gz);
        float n = sqrtf(f->gx*f->gx + f->gy*f->gy + f->gz*f->gz);
        if (n > 0.001f) {
            f->gx /= n;
            f->gy /= n;
            f->gz /= n;
        }
    } else if (!f->initialized) {
        return false;
    }

    /* A field nearly parallel to gravity cannot provide a reliable heading.
     * Reject large local magnetic disturbances instead of fitting a turn. */
    float vertical = f->gx*mag[0] + f->gy*mag[1] + f->gz*mag[2];
    bool good = isfinite(m) && m*m - vertical*vertical > 0.05f * 0.05f &&
                (!f->initialized || fabsf(m - f->field) < 0.20f * f->field);
    float observed = good ? mahony_heading_with_ref_gravity(
        f->gx, f->gy, f->gz, mag[0], mag[1], mag[2]) : 0.0f;
    observed = wrap(observed);
    if (good) f->observation = observed;
    if (!f->initialized) {
        if (!good) return false;
        f->theta = observed;
        f->omega = f->p01 = 0.0f;
        f->p00 = f->p11 = 10.0f;
        f->field = m;
        f->initialized = true;
        return true;
    }

    /* Exact first-order response over dt with constant PWM. Positive PWM
     * turns right, reducing the angle. Gain from Proxi tests, effective tau from simulation. */
    const float tau = q->tau;
    float decay = expf(-dt / tau);
    float b = tau * (1.0f - decay);
    float target = -0.4f * motor;
    f->theta = wrap(f->theta + b * f->omega + (dt - b) * target);
    f->omega = decay * f->omega + (1.0f - decay) * target;

    /* P' = F P F^T + Q, F = [[1,b],[0,decay]]. Store P01 = P10 once. */
    float p00 = f->p00 + 2.0f*b*f->p01 + b*b*f->p11 + dt*q->q_angle;
    float p01 = decay * (f->p01 + b*f->p11);
    float p11 = decay*decay*f->p11 + dt*q->q_rate;
    if (!good) {
        f->p00 = p00;
        f->p01 = p01;
        f->p11 = p11;
        return false;
    }
    f->field += 0.01f * (m - f->field);
    float error = observed - f->theta;
    if (error > 180.0f) error -= 360.0f;
    if (error < -180.0f) error += 360.0f;
    float s = p00 + q->r_angle;
    float k0 = p00 / s, k1 = p01 / s;
    f->theta = wrap(f->theta + k0 * error);
    f->omega += k1 * error;
    f->p00 = (1.0f - k0) * p00;
    f->p01 = (1.0f - k0) * p01;
    f->p11 = p11 - k1 * p01;
    return true;
}
