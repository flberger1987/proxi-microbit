/* SPDX-License-Identifier: Apache-2.0 */
/* The sensor thread owns calibration, profile, and NVS writes. BLE exchanges
 * short commands and immutable snapshots, never individual model parameters. */
#include "mag_service.h"
#include "mag_model.h"
#include "sensors.h"
#include "motor_driver.h"
#include "robot_state.h"
#include "smp_bt.h"
#include <zephyr/kernel.h>
#include <zephyr/bluetooth/services/nus.h>
#include <zephyr/settings/settings.h>
#include <zephyr/sys/crc.h>
#include <math.h>
#include <string.h>

#define PROFILE_KEY "mag_cal/profile1"
#define MAGIC 0x4d414731U
struct profile {
    uint32_t magic;
    struct mag_calibration cal;
    struct mag_motor motor;
    uint16_t before, after;
    uint8_t has_motor, enabled, coverage, reserved;
    uint32_t crc;
};
static struct profile saved = {.cal = {.scale_x = 1, .scale_y = 1, .scale_z = 1}};
static struct mag_cloud cloud;
static struct mag_trial trial;
static uint32_t start_ms, last_sample;
static uint8_t epoch, coverage;
static uint16_t progress, cv0 = UINT16_MAX, cv1 = UINT16_MAX;
static bool reset_heading, ready;
static atomic_t state, last_cal_ok, lease_ms, leased, config_due;
enum operation { NONE, CALIBRATE, TRAIN, DISCARD, APPLY, ON, OFF };
static atomic_t command;

struct __packed sample_frame {
    uint8_t tag, version;
    uint32_t timestamp;
    int16_t raw[3], corrected[3], accel[3];
    int8_t walk, turn;
    uint16_t progress;
    uint8_t coverage, state, flags, epoch;
    uint16_t before, after;
};
struct __packed calibration_frame {
    uint8_t tag, version;
    int16_t offset[3];
    uint16_t scale[3], before, after;
    uint8_t flags, epoch;
};
struct __packed model_frame {
    uint8_t tag, version;
    int16_t effect[4][3];
    uint16_t before, after;
    uint8_t kind, epoch;
};
BUILD_ASSERT(sizeof(struct sample_frame) == 36);
BUILD_ASSERT(sizeof(struct calibration_frame) == 20);
BUILD_ASSERT(sizeof(struct model_frame) == 32);
static struct k_spinlock lock;
static struct sample_frame sample = {.tag = 0xae, .version = 1};
static struct calibration_frame params;
static struct model_frame coefficients;

static uint32_t checksum(const struct profile *p)
{
    return crc32_ieee((const uint8_t *)p, offsetof(struct profile, crc));
}

static int load_profile(const char *key, size_t len, settings_read_cb read_cb, void *arg)
{
    if (!strcmp(key, "profile1")) {
        struct profile p;
        if (len != sizeof(p) || read_cb(arg, &p, sizeof(p)) != sizeof(p) || p.magic != MAGIC ||
            p.crc != checksum(&p) || !mag_cal_valid(&p.cal) || p.has_motor > 1 ||
            p.enabled > p.has_motor || (p.has_motor && !mag_motor_valid(&p.motor)))
            return -EINVAL;
        saved = p;
        coverage = p.coverage;
        cv0 = p.before;
        cv1 = p.after;
        return 0;
    }
    if (!strcmp(key, "data")) {
        /* Existing v3 calibration remains usable. A validated profile wins
         * regardless of the order in which the settings backend enumerates. */
        struct mag_calibration old;
        if (!saved.magic && len == sizeof(old) && read_cb(arg, &old, sizeof(old)) == sizeof(old) &&
            mag_cal_valid(&old)) {
            saved.cal = old;
            saved.before = saved.after = UINT16_MAX;
        }
        return 0;
    }
    return -ENOENT;
}

SETTINGS_STATIC_HANDLER_DEFINE(mag_cal, "mag_cal", NULL, load_profile, NULL, NULL);

static bool commit(struct profile *p)
{
    p->magic = MAGIC;
    p->crc = checksum(p);
    if (settings_save_one(PROFILE_KEY, p, sizeof(*p)))
        return false;
    saved = *p;
    reset_heading = true;
    return true;
}

void mag_service_start(void) { ready = true; }
bool sensors_is_calibrating(void)
{
    return atomic_get(&state) == MAG_CAL || atomic_get(&command) == CALIBRATE;
}
bool sensors_calibration_succeeded(void) { return atomic_get(&last_cal_ok); }
bool mag_training(void) { return atomic_get(&state) == MAG_TRAIN; }

bool sensors_start_calibration(void)
{
    if (!ready || sensors_is_calibrating() || mag_training() || motor_is_active() ||
        robot_get_state() == ROBOT_STATE_OTA)
        return false;
    return atomic_cas(&command, NONE, CALIBRATE);
}

static bool lease_valid(void)
{
    return atomic_get(&leased) && smp_bt_is_connected() &&
           k_uptime_get_32() - (uint32_t)atomic_get(&lease_ms) < 4000;
}

bool mag_bench_begin(void)
{
    return ready && lease_valid() && atomic_get(&state) != MAG_READY &&
           atomic_cas(&command, NONE, TRAIN);
}

void mag_bench_cancel(void)
{
    if (mag_training() || atomic_get(&command) == TRAIN)
        atomic_set(&command, DISCARD);
}

bool mag_bench_target(int *direction, int *pwm)
{
    if (!mag_training())
        return false;
    k_spinlock_key_t key = k_spin_lock(&lock);
    struct sample_frame s = sample;
    k_spin_unlock(&lock, key);
    *pwm = 0;
    if (s.state != MAG_TRAIN || !s.timestamp || k_uptime_get_32() - s.timestamp > 150)
        return true; /* Never drive from a previous or stale phase. */
    unsigned step = s.progress / MAG_WINDOW;
    if ((step & 1) && step < MAG_WINDOWS) {
        *direction = (step / 2) % 4;
        *pwm = step < 9 ? 84 : 52;
    }
    return true;
}

static uint8_t flags(int walk, int turn)
{
    enum robot_state mode = robot_get_state();
    bool stopped = !walk && !turn;
    return (saved.cal.valid ? 1 : 0) | (saved.has_motor ? 2 : 0) | (saved.enabled ? 4 : 0) |
           (ready && mode == ROBOT_STATE_IDLE && !motor_is_active() ? 16 : 0) |
           (ready && mode == ROBOT_STATE_CONNECTED && stopped && motor_is_active() ? 32 : 0) |
           (stopped && (mode == ROBOT_STATE_IDLE || mode == ROBOT_STATE_CONNECTED) ? 128 : 0);
}

static void refresh_config(void)
{
    const struct mag_calibration *c = &saved.cal;
    struct calibration_frame p = {
        .tag = 0xaf,
        .version = 1,
        .epoch = epoch,
        .offset = {lroundf(1000 * c->offset_x), lroundf(1000 * c->offset_y),
                   lroundf(1000 * c->offset_z)},
        .scale = {lroundf(10000 * c->scale_x), lroundf(10000 * c->scale_y),
                  lroundf(10000 * c->scale_z)},
        .before = saved.before,
        .after = saved.after,
        .flags = (c->valid ? 1 : 0) | (saved.enabled ? 4 : 0)};
    bool candidate = atomic_get(&state) == MAG_READY;
    bool rejected = atomic_get(&state) == MAG_REJECTED && trial.step == MAG_WINDOWS;
    const struct mag_motor *m = candidate || rejected ? &trial.model : &saved.motor;
    struct model_frame model = {.tag = 0xb0,
                                .version = 1,
                                .epoch = epoch,
                                .kind = candidate ? 2 : (rejected ? 3 : saved.has_motor),
                                .before = m->before,
                                .after = m->after};
    memcpy(model.effect, m->effect, sizeof(model.effect));
    k_spinlock_key_t key = k_spin_lock(&lock);
    params = p;
    coefficients = model;
    k_spin_unlock(&lock, key);
    atomic_set(&config_due, 1);
}

static void transition(enum mag_state next)
{
    if (atomic_set(&state, next) == MAG_CAL)
        reset_heading = true;
    refresh_config();
    printk("Magnetometer: state %d\n", next);
}

static void process(enum operation op, uint32_t now)
{
    int8_t walk, turn;
    motor_get_duty(&walk, &turn);
    uint8_t f = flags(walk, turn);
    if (op == DISCARD) {
        if (sensors_is_calibrating() || mag_training() || atomic_get(&state) == MAG_READY)
            transition(MAG_CANCELLED);
        return;
    }
    if (atomic_get(&state) == MAG_CAL || mag_training())
        return;
    if (op == CALIBRATE) {
        if (motor_is_active() || robot_get_state() == ROBOT_STATE_OTA) {
            transition(MAG_BUSY);
            return;
        }
        atomic_clear(&last_cal_ok);
        memset(&cloud, 0, sizeof(cloud));
        cv0 = cv1 = UINT16_MAX;
        coverage = progress = 0;
        start_ms = now;
        ++epoch;
        transition(MAG_CAL);
        return;
    }
    if (op == TRAIN) {
        if (now - last_sample > 250 || !(f & 32) || !saved.cal.valid || !lease_valid()) {
            transition(MAG_BUSY);
            return;
        }
        memset(&trial, 0, sizeof(trial));
        progress = 0;
        start_ms = now;
        ++epoch;
        transition(MAG_TRAIN);
        return;
    }
    if (!(f & 128) || !saved.cal.valid || now - last_sample > 250)
        return;
    struct profile next = saved;
    if (op == APPLY && atomic_get(&state) == MAG_READY && mag_motor_valid(&trial.model)) {
        next.motor = trial.model;
        next.has_motor = next.enabled = 1;
    } else if ((op == ON || op == OFF) && saved.has_motor && atomic_get(&state) != MAG_READY) {
        next.enabled = (op == ON);
    } else
        return;
    transition(!commit(&next) ? MAG_FLASH : (next.enabled ? MAG_APPLIED : MAG_DISABLED));
}

void mag_service_tick(void)
{
    uint32_t now = k_uptime_get_32();
    enum operation op = atomic_set(&command, NONE);
    if (op != NONE)
        process(op, now);
    if (atomic_get(&state) == MAG_CAL) {
        if (motor_is_active())
            transition(MAG_INTERRUPTED);
        else if (now - start_ms > 45000)
            transition(MAG_TIMEOUT);
    } else if (mag_training()) {
        if (!lease_valid() || robot_get_state() != ROBOT_STATE_CONNECTED || !motor_is_active())
            transition(MAG_INTERRUPTED);
        else if (now - start_ms > 180000)
            transition(MAG_TIMEOUT);
        else if (now - last_sample > 150) {
            trial.count = 0;
            trial.baseline_seen = false;
        }
    } else if (atomic_get(&state) == MAG_READY && !smp_bt_is_connected()) {
        transition(MAG_INTERRUPTED);
    }
    if (!params.tag)
        refresh_config();
}

void mag_service_invalid(void)
{
    last_sample = 0;
    if (mag_training() || sensors_is_calibrating())
        transition(MAG_SENSOR_ERROR);
    k_spinlock_key_t key = k_spin_lock(&lock);
    sample.timestamp = 0;
    k_spin_unlock(&lock, key);
}

/* Called for each successful sensor fetch, before heading estimation. */
bool mag_service_sample(float field[3], const int16_t gravity[3])
{
    int8_t walk, turn;
    motor_get_duty(&walk, &turn);
    int16_t raw[3];
    for (int i = 0; i < 3; ++i) {
        if (!isfinite(field[i]) || fabsf(field[i]) > 32.0f) {
            mag_service_invalid();
            return false;
        }
        raw[i] = (int16_t)lroundf(1000 * field[i]);
    }
    last_sample = k_uptime_get_32();
    if (atomic_get(&state) == MAG_CAL) {
        mag_collect(&cloud, raw, gravity);
        progress = cloud.count;
        coverage = cloud.coverage;
        if (progress == MAG_SAMPLES) {
            /* A new static fit invalidates the previously trained model.
             * Save both together so a failed write preserves the old pair. */
            struct profile next = {0};
            enum mag_state result = mag_evaluate(&cloud, &next.cal, &cv0, &cv1);
            if (result == MAG_SAVED) {
                next.before = cv0;
                next.after = cv1;
                next.coverage = coverage;
                if (!commit(&next))
                    result = MAG_FLASH;
            }
            atomic_set(&last_cal_ok, result == MAG_SAVED);
            transition(result);
        }
    } else if (mag_training()) {
        enum mag_state result = mag_trial_feed(&trial, raw, gravity, walk, turn);
        progress = trial.step * MAG_WINDOW + trial.count;
        if (result != MAG_TRAIN)
            transition(result);
    }
    bool applied = mag_correct(&saved.cal, saved.enabled ? &saved.motor : NULL, walk, turn,
                               field) == MAG_ADJUSTED;
    struct sample_frame msg = {.tag = 0xae,
                               .version = 1,
                               .timestamp = last_sample,
                               .walk = walk,
                               .turn = turn,
                               .coverage = (coverage & 0x3f) |
                                           (mag_training() ? (uint8_t)(trial.retry << 6) : 0),
                               .progress = progress,
                               .state = atomic_get(&state),
                               .flags = flags(walk, turn) | (applied ? 8 : 0),
                               .epoch = epoch,
                               .before = cv0,
                               .after = cv1};
    memcpy(msg.raw, raw, sizeof(raw));
    memcpy(msg.accel, gravity, sizeof(msg.accel));
    for (int i = 0; i < 3; i++)
        msg.corrected[i] = (int16_t)lroundf(fmaxf(-32767, fminf(32767, field[i] * 1000)));
    k_spinlock_key_t key = k_spin_lock(&lock);
    sample = msg;
    k_spin_unlock(&lock, key);
    bool reset = reset_heading;
    reset_heading = false;
    return reset;
}

bool mag_service_command(struct bt_conn *conn, const char *cmd)
{
    if (!strcmp(cmd, "MAG?")) {
        atomic_set(&lease_ms, (atomic_val_t)k_uptime_get_32());
        atomic_set(&leased, 1);
        atomic_set(&config_due, 1);
        return true;
    }
    enum operation op;
    if (!strcmp(cmd, "MTRAIN"))
        op = TRAIN;
    else if (!strcmp(cmd, "MCANCEL"))
        op = DISCARD;
    else if (!strcmp(cmd, "MAPPLY"))
        op = APPLY;
    else if (!strcmp(cmd, "MON"))
        op = ON;
    else if (!strcmp(cmd, "MOFF"))
        op = OFF;
    else
        return false;
    if (!ready || !lease_valid() || !atomic_cas(&command, NONE, op))
        bt_nus_send(conn, "MAG:BUSY\r\n", 10);
    else
        bt_nus_send(conn, "MAG:QUEUED\r\n", 12);
    return true;
}

/* Called exclusively by the sampling thread, with the original sensor axes
 * already transformed to the robot frame. Do not advance the 20 Hz estimator. */
uint16_t mag_fft_values(const float mag[3], int walk, int turn, int16_t out[3], uint8_t *flags)
{
    float field[3] = {mag[0], mag[1], mag[2]};
    enum mag_adjustment adjustment =
        mag_correct(&saved.cal, saved.enabled ? &saved.motor : NULL, walk, turn, field);
    for (unsigned i=0;i<3;i++)
        out[i]=(int16_t)lroundf(fmaxf(-32767, fminf(32767, field[i]*1000)));
    *flags=(saved.cal.valid ? 1:0) | (saved.enabled ? 2:0) |
           (adjustment == MAG_LIMITED ? 4:0);
    uint32_t id=checksum(&saved);
    return (uint16_t)(id^(id>>16));
}

void mag_service_stream(void)
{
    if (!lease_valid())
        return;
    struct sample_frame s;
    struct calibration_frame p;
    struct model_frame m;
    k_spinlock_key_t key = k_spin_lock(&lock);
    s = sample;
    p = params;
    m = coefficients;
    k_spin_unlock(&lock, key);
    if (!ready || !s.timestamp || k_uptime_get_32() - s.timestamp > 250) {
        s.flags = 64;
        s.state = ready ? atomic_get(&state) : MAG_SENSOR_ERROR;
    }
    bt_nus_send(NULL, (const uint8_t *)&s, sizeof(s));
    if (p.tag && atomic_cas(&config_due, 1, 0)) {
        bt_nus_send(NULL, (const uint8_t *)&p, sizeof(p));
        bt_nus_send(NULL, (const uint8_t *)&m, sizeof(m));
    }
}
