/* SPDX-License-Identifier: Apache-2.0 */
/* Local polar planner. Positive angles are CCW (left), positive yaw commands
 * turn the motor clockwise. Each stop samples BOTH IR sensors at one bearing.
 * The application, offline demo, and host tests run this same state machine. */
#include "nav_core.h"
#include <math.h>
#include <string.h>

/* LB/RB only. All other turns retain the navigation speed limit. */
#define BUMPER_WALK_MM 270U /* held only, both sensors strictly above this */
#define BUMPER_RATE_DPS 36.f
#define BUMPER_STALL_MS 1700U
#define BOOST_AFTER_MS 350U
#define BOOST_INTERVAL_MS 250U
#define BOOST_LENGTH_MS 100U

static float wrap(float x)
{
    while (x < 0)
        x += 360;
    while (x >= 360)
        x -= 360;
    return x;
}

float nav_delta(float to, float from)
{
    float d = to - from;
    if (d > 180)
        d -= 360;
    if (d < -180)
        d += 360;
    return d;
}

static uint16_t smaller(uint16_t a, uint16_t b) { return a < b ? a : b; }
static uint16_t left(const struct nav_input *i) { return smaller(i->left, i->fast_left); }
static uint16_t right(const struct nav_input *i) { return smaller(i->right, i->fast_right); }
static bool ir_valid(const struct nav_input *i)
{
    return i->ir_ok && i->now - i->ir_ms <= NAV_FRESH_MS && left(i) >= 100 && right(i) >= 100 &&
           i->left <= 550 && i->right <= 550 && i->fast_left <= 550 && i->fast_right <= 550;
}
static bool imu_valid(const struct nav_input *i)
{
    return i->imu_ok && i->now - i->imu_ms <= NAV_FRESH_MS && isfinite(i->yaw) &&
           isfinite(i->gravity) && i->heading >= 0 && i->heading < 360 && i->magnetic >= 0 &&
           i->magnetic < 360;
}

static void reset_selection(struct nav_core *n)
{
    n->chosen = n->cursor = n->gap_start = NAV_NO_SECTOR;
    n->gap_size = 0;
}

static void enter(struct nav_core *n, enum autonav_state s, enum nav_reason r, uint32_t now)
{
    n->entered = now;
    n->state = s;
    n->reason = r;
    n->linear = 0;
    n->yaw_target = 0;
    n->samples = 0;
    n->near_mm = UINT16_MAX;
    n->far_mm = 0;
}
void nav_block(struct nav_core *n, enum nav_reason r)
{
    n->bumper = BUMPER_NONE;
    n->pending_pairs = 0;
    n->scanning = false;
    reset_selection(n);
    enter(n, AUTONAV_BLOCKED, r, 0);
}
void nav_stop(struct nav_core *n, enum nav_reason r)
{
    uint16_t gen = n->generation;
    memset(n, 0, sizeof(*n));
    n->generation = gen;
    reset_selection(n);
    n->reason = r;
}
void nav_start(struct nav_core *n, const struct nav_input *i, bool survey)
{
    nav_stop(n, NAV_NONE);
    n->survey = survey;
    n->preferred = n->origin = n->target = imu_valid(i) ? i->heading : 0;
    n->previous = n->previous_mag = n->target;
    n->last_ir = i->ir_ms;
    n->last_imu = i->imu_ms;
    enter(n, AUTONAV_CHECKING, survey ? NAV_SURVEY : NAV_START, i->now);
    if (!ir_valid(i))
        nav_block(n, NAV_IR_LOST);
    else if (!imu_valid(i))
        nav_block(n, NAV_MAG_LOST);
}

static bool avoided(const struct nav_core *n, float heading, uint32_t now)
{
    for (int j = 0; j < n->avoid_count; j++)
        if (now - n->failure_time[j] < 90000U && fabsf(nav_delta(heading, n->avoid[j])) <= 21)
            return true;
    return false;
}

static float bearing(const struct nav_core *n, int idx)
{
    return wrap(n->origin + idx * NAV_STEP_DEG);
}

static bool eligible(const struct nav_core *n, int j, uint32_t now)
{
    const struct nav_sector *s = &n->map[j];
    return !n->historical && s->mm >= OBSTACLE_DIST_SLOW && !s->unstable &&
           now - s->timestamp < NAV_MAP_MS && !avoided(n, bearing(n, j), now);
}

bool nav_pick_gap(struct nav_core *n, uint32_t now)
{
    reset_selection(n);
    float best = -1;
    /* Require two supported flanks around a centre. Unknown and noisy sectors
     * break a run. Modular indexing joins neighbours across the 0/360 seam. */
    for (int j = 0; j < NAV_SECTORS; j++) {
        if (!eligible(n, j, now))
            continue;
        int length = 1;
        while (length < NAV_SECTORS && eligible(n, (j + length) % NAV_SECTORS, now))
            ++length;
        if (length < 3)
            continue;
        if (length < NAV_SECTORS && eligible(n, (j + NAV_SECTORS - 1) % NAV_SECTORS, now))
            continue;
        for (int offset = (length - 1) / 2; offset <= length / 2; offset++) {
            int k = (j + offset) % NAV_SECTORS;
            float angle = bearing(n, k);
            int clearance = 550;
            for (int d = -1; d <= 1; d++)
                clearance = smaller(clearance, n->map[(k + d + NAV_SECTORS) % NAV_SECTORS].mm);
            /* Prefer width, then clearance and proximity to the desired course. */
            float score = length * 400 + clearance - fabsf(nav_delta(angle, n->preferred));
            if (score > best) {
                best = score;
                n->chosen = k;
                n->gap_start = j;
                n->gap_size = length;
            }
        }
    }
    return n->chosen != NAV_NO_SECTOR;
}

static void turn(struct nav_core *n, const struct nav_input *i, float angle,
                 enum autonav_state state, enum nav_reason why, bool correction)
{
    enter(n, state, why, i->now);
    if (!correction) {
        n->turn_start = i->now;
        n->retries = 0;
    }
    n->last_boost = i->now - BOOST_INTERVAL_MS;
    n->last_progress = i->now;
    n->previous = i->heading;
    n->previous_mag = i->magnetic;
    n->accumulated = n->measured = n->best_progress = 0;
    n->turn_goal = angle;
    n->target = wrap(i->heading + angle);
}

bool nav_relative(struct nav_core *n, const struct nav_input *i, int degrees)
{
    if (n->state != AUTONAV_HEADING_HOLD || !imu_valid(i) || !ir_valid(i) ||
        (degrees != 90 && degrees != -90 && degrees != 180))
        return false;
    n->preferred = wrap(i->heading + degrees);
    n->scanning = false;
    reset_selection(n);
    turn(n, i, (float)degrees, AUTONAV_TURNING, NAV_REQUEST, false);
    return true;
}

void nav_bumper_start(struct nav_core *n, const struct nav_input *i, bool left_turn)
{
    nav_start(n, i, false);
    if (n->state == AUTONAV_BLOCKED)
        return;
    if (!i->stopped || smaller(left(i), right(i)) <= OBSTACLE_DIST_STOP) {
        nav_block(n, i->stopped ? NAV_TOO_CLOSE : NAV_DRIVER);
        return;
    }
    n->bumper = BUMPER_HELD;
    turn(n, i, left_turn ? 90 : -90, AUTONAV_TURNING, NAV_REQUEST, false);
    n->preferred = n->target;
}

static void start_probe(struct nav_core *n, const struct nav_input *i)
{
    n->scanning = false;
    /* Periodic stops on the same path must not extend map visibility. */
    if (!n->historical)
        n->retired_ms = i->now;
    n->historical = true;
    n->motion_start = i->now;
    n->caution = false;
    n->previous_mm = smaller(left(i), right(i));
    enter(n, AUTONAV_PROBING, NAV_VERIFIED, i->now);
}

static void retry(struct nav_core *n, const struct nav_input *i)
{
    /* Remember absolute failed directions even when the next map is rebased. */
    unsigned slot = n->failures % 2;
    n->avoid[slot] = i->heading;
    n->failure_time[slot] = i->now;
    if (n->avoid_count < 2)
        ++n->avoid_count;
    if (++n->failures >= 3) {
        nav_block(n, NAV_REPEATED);
        return;
    }
    n->scanning = false;
    reset_selection(n);
    enter(n, AUTONAV_CHECKING, NAV_RETRY, i->now);
}

static void scan_position(struct nav_core *n, const struct nav_input *i)
{
    /* Scan 0,20,40,60 on the favoured side, then -20,-40,-60.
     * Extend from the second side around the rear, visiting each sector once. */
    int count = 0;
    for (int j = 0; j < NAV_SECTORS; j++)
        if (n->map[j].mm)
            ++count;
    if (n->survey && count == NAV_SECTORS) {
        n->cursor = NAV_NO_SECTOR;
        turn(n, i, nav_delta(n->origin, i->heading), AUTONAV_TURNING, NAV_SURVEY, false);
        return;
    }
    if (!n->survey && (count == 7 || count == NAV_SECTORS)) {
        if (nav_pick_gap(n, i->now)) {
            turn(n, i, nav_delta(bearing(n, n->chosen), i->heading), AUTONAV_TURNING, NAV_GAP,
                 false);
            return;
        }
        if (count == NAV_SECTORS) {
            nav_block(n, NAV_NO_GAP);
            return;
        }
        n->expanded = true;
    }
    int step = (n->survey || count <= 3) ? count : 3 - count;
    n->cursor = (n->sign * step + NAV_SECTORS) % NAV_SECTORS;
    turn(n, i, nav_delta(bearing(n, n->cursor), i->heading), AUTONAV_SCANNING,
         n->survey     ? NAV_SURVEY
         : n->expanded ? NAV_EXTENDED
                       : NAV_SEARCH,
         false);
}

static void start_scan(struct nav_core *n, const struct nav_input *i)
{
    memset(n->map, 0, sizeof(n->map));
    reset_selection(n);
    n->generation++;
    n->scanning = true;
    n->historical = false;
    n->expanded = n->survey;
    n->scan_start = i->now;
    n->origin = i->heading;
    n->sign = left(i) >= right(i) ? 1 : -1;
    n->map[0] = (struct nav_sector){i->ir_ms, n->near_mm, n->far_mm - n->near_mm > 100};
    scan_position(n, i);
}

static void rotating(struct nav_core *n, const struct nav_input *i, float rate_limit)
{
    if (i->now - n->turn_start >= AUTONAV_TURNING_TIMEOUT) {
        nav_block(n, NAV_TURN_TIMEOUT);
        return;
    }
    /* Track filtered motion and independent magnetometer progress. A motor
     * prediction alone must never count as a successful turn. */
    float step = nav_delta(i->heading, n->previous);
    float observed = nav_delta(i->magnetic, n->previous_mag);
    if (fabsf(step) > 18 || fabsf(observed) > 30) {
        nav_block(n, NAV_MAG_LOST);
        return;
    }
    n->accumulated += step;
    n->measured += observed;
    n->previous = i->heading;
    n->previous_mag = i->magnetic;
    float sign = n->turn_goal >= 0 ? 1 : -1;
    float remaining = sign * (n->turn_goal - n->accumulated);
    float stop = 3.f;
    if (n->bumper) {
        /* Reduce lag on fast turns. Limit the magnetic correction to 4.5°
         * and predict 170 ms of coast in the direction of the target. */
        float lag = fmaxf(-6.f, fminf(6.f, n->accumulated - n->measured));
        remaining += .75f * sign * lag;
        stop = fminf(8.f, fmaxf(1.5f, 0.17f * (-sign * i->yaw)));
    }
    if (remaining <= stop) {
        bool scan = n->state == AUTONAV_SCANNING;
        enter(n, scan ? AUTONAV_SETTLING : AUTONAV_VERIFYING, n->reason, i->now);
        return;
    }
    if (sign * n->measured >= n->best_progress + 3) {
        n->best_progress = sign * n->measured;
        n->last_progress = i->now;
    }
    uint32_t idle = i->now - n->last_progress;
    if (idle >= (n->bumper ? BUMPER_STALL_MS : NAV_STALL_MS)) {
        nav_block(n, NAV_STALLED);
        return;
    }
    float rate;
    if (n->bumper) {
        /* Taper over the last 27°. If the motor sticks at low duty, apply
         * a short pulse. Only the compass can reset the stall timer. */
        rate = fminf(BUMPER_RATE_DPS, fmaxf(12.f, remaining * 1.35f));
        if (idle >= BOOST_AFTER_MS && i->now - n->last_boost >= BOOST_INTERVAL_MS)
            n->last_boost = i->now;
        if (i->now - n->last_boost < BOOST_LENGTH_MS)
            rate = fmaxf(rate, 31.f);
    } else {
        rate = fminf(rate_limit, fminf(12.f, fmaxf(8.f, remaining * .85f)));
    }
    n->yaw_target = -sign * rate;
}

static void stationary(struct nav_core *n, const struct nav_input *i)
{
    uint32_t elapsed = i->now - n->entered;
    if (elapsed >= NAV_SETTLE_LIMIT_MS) {
        nav_block(n, NAV_UNSTABLE);
        return;
    }
    if (elapsed < SCAN_SETTLE_TIME || !i->stopped || fabsf(i->yaw) > 5 || i->gravity < .85f ||
        i->gravity > 1.15f || fabsf(nav_delta(i->magnetic, i->heading)) > 8) {
        n->samples = 0;
        n->near_mm = UINT16_MAX;
        n->far_mm = 0;
        return;
    }
    if (n->state != AUTONAV_CHECKING) {
        float err = nav_delta(n->target, i->heading);
        if (fabsf(err) > 6) {
            if (++n->retries > 2 || i->now - n->turn_start >= AUTONAV_TURNING_TIMEOUT) {
                nav_block(n, NAV_UNSTABLE);
                return;
            }
            turn(n, i, err, n->state == AUTONAV_SETTLING ? AUTONAV_SCANNING : AUTONAV_TURNING,
                 n->reason, true);
            return;
        }
    }
    /* The independent compass must agree with the intended bearing too. */
    if (n->state != AUTONAV_CHECKING && fabsf(nav_delta(n->target, i->magnetic)) > 9) {
        n->samples = 0;
        n->near_mm = UINT16_MAX;
        n->far_mm = 0;
        return;
    }
    /* Four distinct, post-stop IR and heading timestamps. */
    if (n->last_ir == i->ir_ms || n->last_imu == i->imu_ms ||
        i->now - i->ir_ms > elapsed - SCAN_SETTLE_TIME ||
        i->now - i->imu_ms > elapsed - SCAN_SETTLE_TIME)
        return;
    n->last_ir = i->ir_ms;
    n->last_imu = i->imu_ms;
    if (!n->samples)
        n->sample_heading = i->heading;
    if (fabsf(nav_delta(i->heading, n->sample_heading)) > 3) {
        n->samples = 0;
        n->near_mm = UINT16_MAX;
        n->far_mm = 0;
        return;
    }
    uint16_t d = smaller(left(i), right(i));
    n->near_mm = smaller(d, n->near_mm);
    if (d > n->far_mm)
        n->far_mm = d;
    if (++n->samples < NAV_SAMPLES)
        return;
    bool stable = n->far_mm - n->near_mm <= 100;
    bool open = stable && n->near_mm >= OBSTACLE_DIST_SLOW && !avoided(n, i->heading, i->now);
    if (n->state == AUTONAV_VERIFYING && n->chosen < NAV_SECTORS) {
        /* The two supporting sectors must not have expired during the turn. */
        for (int d = -1; d <= 1; d++) {
            if (!eligible(n, (n->chosen + d + NAV_SECTORS) % NAV_SECTORS, i->now)) {
                open = false;
            }
        }
    }
    /* Never explore, scan or retry a blocked path on a bumper request. */
    if (n->bumper) {
        if (n->bumper == BUMPER_TURN_ONLY)
            nav_stop(n, NAV_VERIFIED);
        else if (!stable || n->near_mm <= BUMPER_WALK_MM)
            nav_block(n, NAV_NEAR);
        else {
            n->caution = n->near_mm < OBSTACLE_DIST_SLOW;
            enter(n, AUTONAV_HEADING_HOLD, NAV_CRUISE, i->now);
        }
        return;
    }
    if (n->state == AUTONAV_SETTLING) {
        n->map[n->cursor] = (struct nav_sector){i->ir_ms, n->near_mm, !stable};
        scan_position(n, i);
    } else if (n->state == AUTONAV_VERIFYING && n->survey) {
        n->scanning = false;
        enter(n, AUTONAV_SURVEYED, NAV_COMPLETE, i->now);
    } else if (n->state == AUTONAV_VERIFYING && !open) {
        retry(n, i);
    } else if (!open || n->survey || n->reason == NAV_RETRY || n->reason == NAV_NEAR) {
        start_scan(n, i);
    } else {
        if (n->reason == NAV_START)
            n->target = n->preferred = i->heading;
        start_probe(n, i);
    }
}

void nav_update(struct nav_core *n, const struct nav_input *i, float rate_limit)
{
    n->linear = 0;
    n->yaw_target = 0;
    if (n->state == AUTONAV_DISABLED || n->state == AUTONAV_BLOCKED || n->state == AUTONAV_SURVEYED)
        return;
    if (!isfinite(rate_limit) || rate_limit < 2) {
        nav_block(n, NAV_DRIVER);
        return;
    }
    bool ir = ir_valid(i);
    bool imu = imu_valid(i);
    uint16_t d = smaller(left(i), right(i));
    if (ir && d <= (n->bumper ? OBSTACLE_DIST_STOP : 110)) {
        nav_block(n, NAV_TOO_CLOSE);
        return;
    }
    /* Stop immediately on a rejected sample. A bumper turn may wait for
     * two fresh pairs while stationary. Never resume a walking motor, or
     * treat stale timestamps, bad ranges or invalid angles as a dropout. */
    if (n->pending_pairs && i->now - n->pause_start >= 200U) {
        nav_block(n, n->pause_reason);
        return;
    }
    if (!ir || !imu) {
        enum nav_reason why = ir ? NAV_MAG_LOST : NAV_IR_LOST;
        if (n->bumper && n->state != AUTONAV_HEADING_HOLD && !n->pending_pairs &&
            ((imu && !i->ir_ok) || (ir && !i->imu_ok)) &&
            i->now - i->ir_ms <= 100U && i->now - i->imu_ms <= 100U) {
            n->pause_start = i->now;
            n->pause_reason = why;
            n->pending_pairs = 2;
            n->last_ir = i->ir_ms;
            n->last_imu = i->imu_ms;
            n->samples = 0;
            n->near_mm = UINT16_MAX;
            n->far_mm = 0;
            return;
        }
        nav_block(n, why);
        return;
    }
    if (n->pending_pairs) {
        if (i->ir_ms == n->last_ir || i->imu_ms == n->last_imu)
            return;
        n->last_ir = i->ir_ms;
        n->last_imu = i->imu_ms;
        if (--n->pending_pairs)
            return;
    }
    if (n->scanning && i->now - n->scan_start >= NAV_SCAN_LIMIT_MS) {
        nav_block(n, NAV_SCAN_TIMEOUT);
        return;
    }
    switch (n->state) {
    case AUTONAV_SCANNING:
    case AUTONAV_TURNING:
        /* Allow the second half of an LB+RB chord to arrive before driving. */
        if (n->bumper && i->now - n->turn_start < 120U)
            return;
        rotating(n, i, rate_limit);
        return;
    case AUTONAV_CHECKING:
    case AUTONAV_VERIFYING:
    case AUTONAV_SETTLING:
        stationary(n, i);
        return;
    case AUTONAV_PROBING:
    case AUTONAV_HEADING_HOLD:
        break;
    default:
        nav_block(n, NAV_DRIVER);
        return;
    }
    uint32_t walking = i->now - n->motion_start;
    if (fabsf(nav_delta(n->target, i->heading)) > 25) {
        nav_block(n, NAV_COURSE);
        return;
    }
    if (n->bumper) {
        if (n->bumper != BUMPER_HELD || d <= BUMPER_WALK_MM) {
            nav_block(n, NAV_NEAR);
            return;
        }
        /* Slow immediately. Require four distinct clear pairs to speed up. */
        if (d < OBSTACLE_DIST_SLOW) {
            n->caution = true;
            n->samples = 0;
        } else if (n->caution && i->ir_ms != n->last_ir) {
            n->last_ir = i->ir_ms;
            if (++n->samples == NAV_SAMPLES)
                n->caution = false;
        }
        n->linear = n->caution ? 60 : 75; /* 68% or 80% PWM */
        return;
    }
    if (d <= OBSTACLE_DIST_STOP || (n->state == AUTONAV_PROBING && d < OBSTACLE_DIST_SLOW)) {
        if (walking < 1100)
            retry(n, i);
        else
            enter(n, AUTONAV_CHECKING, NAV_NEAR, i->now);
        return;
    }
    if (walking >= NAV_LEG_MS) {
        n->failures = n->avoid_count = 0;
        enter(n, AUTONAV_CHECKING, NAV_RECHECK, i->now);
        return;
    }
    if (n->state == AUTONAV_PROBING && walking >= NAV_PROBE_MS)
        enter(n, AUTONAV_HEADING_HOLD, NAV_CRUISE, i->now);
    if (n->previous_mm > d + 35) {
        n->caution = true;
        n->caution_time = i->now;
    }
    n->previous_mm = d;
    if (i->now - n->caution_time >= 350)
        n->caution = false;
    int speed = AUTONAV_SPEED_LINEAR;
    if (d < OBSTACLE_DIST_SLOW)
        speed = AUTONAV_PROBE_LINEAR + (speed - AUTONAV_PROBE_LINEAR) * (d - OBSTACLE_DIST_STOP) /
                                           (OBSTACLE_DIST_SLOW - OBSTACLE_DIST_STOP);
    /* A repeated weak return can mean long range OR a poorly reflecting target. */
    if (i->at_ir_limit || i->fast_left == 550 || i->fast_right == 550)
        speed = smaller(speed, 45);
    if (n->state == AUTONAV_PROBING || n->caution)
        speed = AUTONAV_PROBE_LINEAR;
    n->linear = speed;
}

static uint16_t degrees10(float a) { return (uint16_t)(wrap(a) * 10 + .5f) % 3600; }
void nav_radar(const struct nav_core *n, const struct nav_input *i, struct radar_map *m,
               struct radar_detail *d)
{
    bool compass = imu_valid(i), ir = ir_valid(i);
    float hdg = compass ? i->heading : 0;
    bool active = n->state != AUTONAV_DISABLED;
    bool target = active && n->state != AUTONAV_BLOCKED && n->state != AUTONAV_SURVEYED;
    bool old_map = n->historical && i->now - n->retired_ms >= 10000;
    *m = (struct radar_map){.tag = 0xb3,
                            .version = 1,
                            .ms = i->now,
                            .heading = compass ? degrees10(hdg) : UINT16_MAX,
                            .origin = degrees10(active ? n->origin : hdg),
                            .target = target ? degrees10(n->target) : UINT16_MAX,
                            .state = n->state,
                            .reason = n->reason,
                            .flags = (active ? 1 : 0) | (ir ? 2 : 0) | (compass ? 4 : 0) |
                                     (n->expanded ? 8 : 0) | (n->historical ? 16 : 0) |
                                     (n->survey ? 32 : 0) | (i->stopped ? 64 : 0) |
                                     (n->caution ? 128 : 0),
                            .chosen = active && !old_map ? n->chosen : NAV_NO_SECTOR,
                            .left = ir ? left(i) / 10 : 0,
                            .right = ir ? right(i) / 10 : 0};
    *d = (struct radar_detail){
        .tag = 0xb4,
        .version = 1,
        .ms = i->now,
        .preferred = active ? degrees10(n->preferred) : UINT16_MAX,
        .generation = n->generation,
        .remaining = target && compass ? (int16_t)(nav_delta(n->target, hdg) * 10) : 0,
        .yaw = compass ? (int16_t)(i->yaw * 10) : 0,
        .cursor = active ? n->cursor : NAV_NO_SECTOR,
        .gap_start = active && !old_map ? n->gap_start : NAV_NO_SECTOR,
        .gap_size = old_map ? 0 : n->gap_size,
        .samples = n->samples};
    for (int j = 0; j < NAV_SECTORS; j++) {
        const struct nav_sector *s = &n->map[j];
        uint32_t age = i->now - s->timestamp;
        bool valid = active && s->mm && age < NAV_MAP_MS && !old_map;
        d->age[j] = valid ? age / 1000 : 255;
        m->cells[j] = (valid ? s->mm / 10 : 0) | (valid && s->unstable ? 64 : 0) |
                      (active && avoided(n, bearing(n, j), i->now) ? 128 : 0);
    }
}
