/* SPDX-License-Identifier: Apache-2.0 */
#include "mag_fft.h"
#include <math.h>
#include <stdlib.h>
#include <string.h>

_Static_assert(sizeof(struct fft_point) == 24, "raw capture layout");
_Static_assert(FFT_N == 512, "protocol v1 window");
#define TAU 6.283185307179586f

/* Only the lower-priority telemetry worker uses the workspace. */
static float re[FFT_N], im[FFT_N], power[FFT_BINS];

static bool matches(const struct fft_capture *c, const struct fft_point *p)
{
    if (!c->scene)
        return !p->walk && !p->turn;
    int duty = c->direction < 2 ? p->walk : p->turn;
    int other = c->direction < 2 ? p->turn : p->walk;
    if (c->direction & 1)
        duty = -duty;
    return !other && abs(duty - c->target) <= 10;
}

void fft_collect(struct fft_capture *c, const struct fft_point *p, bool overrun)
{
    if (c->phase == FFT_ARMED) {
        /* Let the sensor drain any backlog from normal operation. */
        c->stable = !overrun && matches(c, p) ? c->stable + 1 : 0;
        if (c->stable >= 50)
            c->phase = FFT_RECORDING;
        return;
    }
    if (c->phase != FFT_RECORDING)
        return;
    if (overrun)
        c->reason = FFT_OVERRUN;
    else if (!matches(c, p))
        c->reason = FFT_DRIVE;
    else if (c->count) {
        uint32_t dt = p->us - c->start - c->data[c->count - 1].us;
        if (dt < 3500 || dt > 16500)
            c->reason = FFT_GAP;
    }
    if (c->reason) {
        c->phase = FFT_FAILED;
        return;
    }
    if (!c->count)
        c->start = p->us;
    c->data[c->count] = *p;
    c->data[c->count].us -= c->start;
    if (++c->count == FFT_N) {
        float fs = (FFT_N - 1) * 1.0e6f / (p->us - c->start);
        c->reason = (fs >= 90 && fs <= 110) ? FFT_OK : FFT_RATE;
        c->phase = c->reason ? FFT_FAILED : FFT_COMPUTE;
    }
}

/* In-place radix-2 FFT, negative exponential convention. */
static void transform(void)
{
    unsigned j = 0;
    for (unsigned i = 1; i < FFT_N; i++) {
        unsigned bit = FFT_N >> 1;
        while (j & bit) {
            j ^= bit;
            bit >>= 1;
        }
        j ^= bit;
        if (i < j) {
            float tmp = re[j];
            re[j] = re[i];
            re[i] = tmp;
        } /* im initially zero */
    }
    for (unsigned n = 2; n <= FFT_N; n *= 2) {
        float angle = -TAU / n;
        float cs = cosf(angle), sn = sinf(angle);
        float wr = 1, wi = 0;
        for (unsigned k = 0; k < n / 2; k++) {
            for (unsigned a = k; a < FFT_N; a += n) {
                unsigned b = a + n / 2;
                float tr = wr * re[b] - wi * im[b], ti = wr * im[b] + wi * re[b];
                re[b] = re[a] - tr;
                im[b] = im[a] - ti;
                re[a] += tr;
                im[a] += ti;
            }
            float next = wr * cs - wi * sn;
            wi = wr * sn + wi * cs;
            wr = next;
        }
    }
}

void fft_analyze(const struct fft_point *points, bool corrected, struct fft_result *result)
{
    float energy = 0;
    memset(power, 0, sizeof(power));
    for (int axis = 0; axis < 3; axis++) {
        int32_t sum = 0;
        for (int i = 0; i < FFT_N; i++) {
            int v = corrected ? points[i].used[axis] : points[i].raw[axis];
            sum += v;
            re[i] = v;
        }
        float mean = (float)sum / FFT_N;
        for (int i = 0; i < FFT_N; i++) {
            float x = .1f * (re[i] - mean); /* mG -> µT */
            energy += x * x;
            re[i] = x * (.5f - .5f * cosf(TAU * i / FFT_N)); /* periodic Hann */
            im[i] = 0;
        }
        transform();
        for (unsigned k = 1; k < FFT_BINS; k++) {
            float a = (k == FFT_N / 2 ? 2.0f : 4.0f) / FFT_N;
            power[k] += (re[k] * re[k] + im[k] * im[k]) * a * a;
        }
    }
    /* Restrict reported peaks to the nominal sensor passband, fs/4.
     * Raw samples remain available up to Nyquist on the host. */
    unsigned best = 0;
    for (unsigned k = 1; k <= FFT_N / 4; k++)
        if (power[k] > power[best])
            best = k;
    result->bin = best;
    result->peak = sqrtf(power[best]);
    result->rms = sqrtf(energy / FFT_N);
}
