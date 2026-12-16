/* SPDX-License-Identifier: Apache-2.0
 * Start through two local gamepad edges or a one-use, time-limited Mac
 * request. Both paths use the same local interlocks and motion controller.
 */
#include "dance.h"
#include "audio.h"
#include "autonomous_nav.h"
#include "bench.h"
#include "ble_output.h"
#include "smp_bt.h"
#include "ble_central.h"
#include "fft_service.h"
#include "ir_sensors.h"
#include "mag_service.h"
#include "motor_driver.h"
#include "nav_core.h"
#include "sensors.h"
#include "yaw_controller.h"
#include <zephyr/kernel.h>
#include <zephyr/bluetooth/services/nus.h>
#include <stdio.h>
#include <math.h>
#include <string.h>

enum { IDLE, PLAY, DONE, STOP, NEAR, STALE, BUSY, LINK, PATH, HEADING, LATE, MAC_LOST, MISSED, STALLED, SHOCK };
static K_MUTEX_DEFINE(lock);
static atomic_t status;
static uint32_t first, origin, previous, selection;
static uint8_t song, last_beat;
static bool armed, show_number, driving;
enum { FREILAUF = DANCE_SONGS, RETURN, FACE };
static uint32_t heartbeat, stopped_at, progress_at;
static float home, best;
static uint16_t bearing;
static int8_t direction, approach;
static float coast, ms_degree[2], start_error;
static uint32_t pulse_start, pulse_ms;
static bool short_turn;
static uint8_t attempts, shock;
static uint8_t skip_step;
static bool quiet, remote, held;
static uint32_t requested;
static uint16_t sequence;
static char ticket[5];
static struct bt_conn *requester;
static atomic_t target_tenths;

float dance_target(void) { return (int)atomic_get(&target_tenths) * .1f; }

static bool linked(uint32_t now)
{
    return heartbeat && now - heartbeat < 700U;
}

bool dance_active(void) { return atomic_get(&status) == PLAY; }

static void finish(int reason)
{
    requested = 0;
    armed = show_number = false;
    if (!dance_active())
        return;
    if (reason == DONE) {
        motor_emergency_stop();
        yaw_controller_enable(true);
    } else {
        /* Re-enable only through the usual neutral gamepad handshake. */
        motor_enable(false);
        yaw_controller_enable(false);
    }
    audio_stop();
    atomic_set(&target_tenths, -10);
    driving = false;
    atomic_set(&status, reason);
}

void dance_cancel(void)
{
    k_mutex_lock(&lock, K_FOREVER);
    finish(STOP);
    k_mutex_unlock(&lock);
}

static int blocked(void)
{
    if (!ble_central_is_connected())
        return LINK;
    if (robot_get_state() != ROBOT_STATE_CONNECTED || !motor_is_active() ||
        !robot_bench_ready() || bench_active() || fft_busy() || mag_training() ||
        autonav_is_enabled())
        return BUSY;
    struct nav_input in = {0};
    ir_navigation_sample(&in);
    if (!in.ir_ok || k_uptime_get_32() - in.ir_ms > NAV_FRESH_MS)
        return STALE;
    if (!sensors_heading_fresh())
        return HEADING;
    unsigned gap = MIN(MIN(in.left, in.right), MIN(in.fast_left, in.fast_right));
    if (gap <= OBSTACLE_DIST_STOP)
        return NEAR;
    /* Travelling scores and remote alignment require clearance throughout. */
    return song && gap < OBSTACLE_DIST_SLOW ? PATH : IDLE;
}

static void choose(unsigned index)
{
    requested = 0;
    song = index;
    heartbeat = 0;
    selection = k_uptime_get_32();
    armed = false;
    show_number = true;
    atomic_set(&status, IDLE);
}

static void begin(uint32_t now, bool from_mac)
{
    requested = 0;
    remote = from_mac;
    if (remote)
        heartbeat = now;
    armed = show_number = false;
    motor_emergency_stop();
    yaw_controller_enable(false);
    audio_stop();
    last_beat = 255;
    origin = previous = stopped_at = now;
    home = sensors_get_heading();
    coast = .20f;
    /* Initial feed-forward from the 400 ms floor trial (~21 degrees).
     * For the first short turn, stop before lagging heading catches up. */
    ms_degree[0] = ms_degree[1] = quiet ? 16.f : 13.f;
    approach = attempts = 0;
    direction = shock = 0;
    skip_step = 255;
    atomic_set(&target_tenths, -10);
    atomic_set(&status, PLAY);
}

bool dance_input(uint16_t buttons, uint16_t edge, bool moving)
{
    uint32_t now = k_uptime_get_32();
    bool consume = false;
    k_mutex_lock(&lock, K_FOREVER);
    held = buttons || moving;
    if (held)
        requested = 0;
    if (dance_active()) {
        consume = true;
        if (moving || (edge & ~XBOX_BTN_SHARE))
            finish(STOP);
    } else if (moving || (buttons && buttons != XBOX_BTN_MENU && buttons != XBOX_BTN_SHARE)) {
        armed = false;
    } else if (edge & (XBOX_BTN_MENU | XBOX_BTN_SHARE)) {
        int8_t walk, turn;
        motor_get_duty(&walk, &turn);
        int reason = walk || turn ? BUSY : blocked();
        consume = true;
        if (buttons == XBOX_BTN_SHARE && reason != BUSY) {
            choose(song >= FREILAUF ? 0 : (song + 1U) % DANCE_SONGS);
        } else if (reason || (song >= FREILAUF && !linked(now))) {
            armed = false;
            atomic_set(&status, reason ? reason : MAC_LOST);
        } else if (armed && now - first <= 600U) {
            begin(now, false);
        } else {
            first = now;
            armed = true;
        }
    }
    k_mutex_unlock(&lock);
    return consume;
}

/* The micro:bit owns the time base, stops and the complete control loop. */
static uint32_t sync_tick(uint32_t now)
{
    unsigned elapsed = now - origin;
    if (elapsed < 1000U)
        return dance_lights(18, elapsed >= 500U);
    elapsed -= 1000U;
    bool single = song == FACE;
    if (!single && last_beat == 255) {
        audio_play((enum sound_event)(FLOOR_EVENT + song - FREILAUF));
        last_beat = 254;
    }
    unsigned bars = song == FREILAUF ? 36 : 16;
    unsigned bar = elapsed / 2000U, phase = elapsed % 2000U;
    if (single ? elapsed >= 16000U : bar >= bars) {
        if (single || elapsed >= 2000U * bars + (song == FREILAUF ? 1150U : 500U))
            finish(single ? MISSED : DONE);
        return dance_lights(5, 0);
    }
    struct nav_input in;
    sensors_navigation_sample(&in);
    if (!(home >= 0 && home < 360) || !isfinite(in.heading) || !isfinite(in.yaw) || !isfinite(in.magnetic) ||
        in.heading < 0 || in.heading >= 360) {
        finish(HEADING);
        return 0;
    }
    int cue = single ? 0 : dance_floor[bar + (song == RETURN ? 36 : 0)];
    /* A foot strike can spoil one accelerometer sample. Cut the current
     * impulse immediately and do not resume it. Only a brief, moderate
     * shock in a walking bar is recoverable. Heading and IR stay mandatory. */
    unsigned step = elapsed / 1000U;
    if (!(in.gravity > .65f && in.gravity < 1.35f)) {
        if (cue != DANCE_PAIR || !(in.gravity > .45f && in.gravity < 1.65f) ||
            ++shock >= 3) {
            finish(SHOCK);
            return 0;
        }
        skip_step = step;
    } else {
        shock = 0;
    }
    struct motor_cmd cmd = {0};
    unsigned icon = (elapsed / 500U) & 1 ? 9 : 6;
    if (cue >= DANCE_PAIR) {
        atomic_set(&target_tenths, -10);
        if (cue == DANCE_PAIR && step != skip_step && phase % 1000U < (quiet ? 400U : 300U)) {
            int speed = quiet ? 60 : 85;
            cmd.linear = phase < 1000 ? speed : -speed;
            icon = phase < 1000 ? 7 : 8;
        }
    } else {
        float goal = single ? bearing : home + cue;
        if (goal < 0) goal += 360;
        if (goal >= 360) goal -= 360;
        atomic_set(&target_tenths, (int)(goal * 10));
        float e = nav_delta(goal, in.heading);
        float observed = nav_delta(goal, in.magnetic);
        float distance = fabsf(e);
        int sign = e > 0 ? 1 : -1;
        icon = distance < 3 ? 5 : sign > 0 ? 1 : 2;
        if (last_beat != bar) {
            last_beat = bar;
            if (!single)
                direction = approach = attempts = 0;
        }
        /* Under power the motor field and the yaw observer can both lag.
         * Use a bounded pulse. Calibrate only with an unpowered observation. */
        if (direction && (direction != sign || distance < 2.0f ||
            distance <= 1.0f - coast * sign * in.yaw ||
            (short_turn && now - pulse_start + 22U >= pulse_ms) ||
            (!single && phase >= 1350))) {
            direction = 0;
            stopped_at = now;
        }
        if (!direction && now - stopped_at >= 550 && in.imu_ok) {
            if (approach && short_turn && (single || attempts == 1)) {
                float travel = approach * nav_delta(start_error, observed);
                float span = stopped_at - pulse_start;
                float *rate = &ms_degree[approach > 0];
                if (single) {
                    if (travel > 1.f)
                        *rate = .35f * *rate + .65f * CLAMP(span / travel, 8.f, 85.f);
                    else if ((span >= 300 || attempts >= 4) && distance > 3) {
                        finish(STALLED);
                        return 0;
                    } else
                        *rate = 60;
                } else if (bar <= 2 && travel < 3 && fabsf(start_error - e) < 3) {
                    /* Only classify a sluggish drive from the initial probe,
                     * never from a small correction or a change of direction. */
                    ms_degree[0] = ms_degree[1] = 60;
                } else if (travel > 4 && span >= 120) {
                    /* Do not transfer a correction to the opposite motor polarity. */
                    *rate = .75f * *rate + .25f * CLAMP(span / travel, 11.f, 18.f);
                }
                approach = 0;
            }
            if (single && distance <= 3 && fabsf(observed) <= 5 && fabsf(in.yaw) < 5) {
                finish(DONE);
                return 0;
            }
            if (single && attempts >= 6) {
                finish(MISSED);
                return 0;
            }
            /* At most one correction in a bar. Both observers must agree
             * on direction before a new pulse, including across north. */
            if (distance > (single ? 3 : 5) && (sign * observed > (single ? 2 : 4) || distance > 170) &&
                (single || (attempts < 2 && phase < 1030))) {
                direction = approach = sign;
                attempts++;
                progress_at = pulse_start = now;
                start_error = observed;
                best = sign * observed;
                float rate = ms_degree[sign > 0];
                short_turn = rate < 40 && (distance < 35 || !single);
                pulse_ms = (uint32_t)CLAMP(rate * distance, single ? 55.f : 100.f,
                                           single ? 550.f : attempts > 1 ? 100.f : 200.f);
            }
        }
        if (direction) {
            if (in.imu_ok && direction * observed < best - 2) {
                best = direction * observed;
                progress_at = now;
            }
            if (now - progress_at >= 1000) {
                finish(STALLED);
                return 0;
            }
            cmd.angular = -direction * (!short_turn && distance < 6 ? 48 : quiet ? 60 : 80);
        }
        /* Check both estimates with motors off before allowing another bar. */
        if (!single && phase >= 1850) {
            if (!in.imu_ok || fabsf(observed) > 12 || distance > 10) {
                finish(MISSED);
                return 0;
            }
            /* Learn free deceleration from the signed error once per stopped
             * bar. Do not retain it across dances or correct through a step. */
            if (approach && !short_turn) {
                coast = CLAMP(coast - .020f * approach * observed, .09f, .40f);
                approach = 0;
            }
        }
    }
    if (cmd.angular || cmd.linear) {
        if (motor_submit(&cmd)) {
            finish(BUSY);
            return 0;
        }
        driving = true;
    } else if (driving) {
        motor_emergency_stop();
        stopped_at = now;
        driving = false;
    }
    return dance_lights(icon, (elapsed / 250U) & 1);
}

uint32_t dance_tick(void)
{
    static const uint32_t numbers[] = {
        (4U<<20)|(12U<<15)|(4U<<10)|(4U<<5)|14U,
        (14U<<20)|(1U<<15)|(14U<<10)|(16U<<5)|31U,
        (30U<<20)|(1U<<15)|(14U<<10)|(1U<<5)|30U,
        (17U<<20)|(17U<<15)|(31U<<10)|(1U<<5)|1U,
        (31U<<20)|(16U<<15)|(30U<<10)|(1U<<5)|30U,
        (17U<<20)|(17U<<15)|(31U<<10)|(17U<<5)|17U
    };
    uint32_t pixels = 0;
    k_mutex_lock(&lock, K_FOREVER);
    uint32_t now = k_uptime_get_32();
    if (!dance_active()) {
        if (show_number && now - selection < 800U && robot_get_state() == ROBOT_STATE_CONNECTED &&
            !bench_active() && !mag_training() && !fft_busy() && !sensors_is_calibrating())
            pixels = numbers[song];
        else
            show_number = false;
        goto out;
    }
    int reason = blocked();
    if ((remote || song >= FREILAUF) && (!linked(now) || !ble_output_is_enabled() ||
        !smp_bt_is_connected()))
        reason = MAC_LOST;
    if (reason || now - previous > 150U) {
        finish(reason ? reason : LATE);
        goto out;
    }
    previous = now;
    if (song >= FREILAUF) {
        pixels = sync_tick(now);
        goto out;
    }
    const struct dance_score *s = &dances[song];
    unsigned elapsed = now - origin;
    unsigned beat = elapsed / s->period;
    if (beat >= s->count) {
        finish(DONE);
        goto out;
    }
    const struct dance_beat *b = &s->beat[beat];
    unsigned within = elapsed % s->period;
    if (beat != last_beat) {
        last_beat = beat;
        audio_play((enum sound_event)(DANCE_EVENT + song * DANCE_BEATS + beat));
    }
    int units = b->pulse < 0 ? -b->pulse : b->pulse;
    bool walk = units >= DANCE_WALK;
    if (walk)
        units -= DANCE_WALK;
    if (within < 50U * units) {
        struct motor_cmd cmd = {0};
        if (walk)
            cmd.linear = b->pulse < 0 ? -85 : 85; /* Paired steps with a full beat of rest. */
        else {
            int power = units >= 5 ? 90 : 80;
            cmd.angular = b->pulse < 0 ? -power : power;
        }
        if (motor_submit(&cmd)) {
            finish(BUSY);
            goto out;
        }
        driving = true;
    } else if (driving) {
        motor_emergency_stop();
        driving = false;
    }
    pixels = dance_lights(b->icon, within >= s->period / 2);
out:
    k_mutex_unlock(&lock);
    return pixels;
}

bool dance_command(struct bt_conn *conn, const char *cmd)
{
    if (strncmp(cmd, "DANCE", 5))
        return false;
    char msg[56];
    k_mutex_lock(&lock, K_FOREVER);
    bool ok = true;
    unsigned config = song < FREILAUF ? 0 : (song == FACE ? 2 * bearing : 0) + quiet;
    uint32_t now = k_uptime_get_32();
    if (!strcmp(cmd, "DANCE:STOP")) {
        finish(STOP);
    } else if (!strcmp(cmd, "DANCE:K")) {
        heartbeat = k_uptime_get_32();
    } else if (!strncmp(cmd, "DANCE:ARM", 9) || !strncmp(cmd, "DANCE:GO", 8)) {
        /* Single active dashboard connection. This transaction prevents stale
         * or duplicated starts, it is not an authentication mechanism. */
        bool ask = cmd[6] == 'A';
        bool match = ask ? cmd[9] == '0' + song && !cmd[10] :
            requested && conn == requester && now - requested < 900U &&
            !strcmp(cmd + 8, ticket);
        requested = 0;
        int8_t walk, turn;
        motor_get_duty(&walk, &turn);
        int reason = held || walk || turn || !ble_output_is_enabled() ||
                     !smp_bt_is_connected() ? BUSY : blocked();
        if (dance_active() || !match)
            ok = false;
        else if (reason)
            atomic_set(&status, reason);
        else if (ask) {
            armed = false;
            requester = conn;
            requested = now;
            sequence = (sequence + 1U) % 10000U;
            snprintf(ticket, sizeof(ticket), "%04u", (unsigned)sequence);
            int len = snprintf(msg, sizeof(msg), "DARM:%u,%u,%s\r\n",
                               (unsigned)song, config, ticket);
            k_mutex_unlock(&lock);
            if (len > 0 && len < sizeof(msg))
                bt_nus_send(conn, msg, len);
            return true;
        } else {
            begin(now, true);
        }
    } else if (strcmp(cmd, "DANCE?")) {
        requested = 0;
        int8_t walk, turn;
        motor_get_duty(&walk, &turn);
        size_t len = strlen(cmd);
        if (dance_active() || walk || turn || bench_active() || autonav_is_enabled() ||
            mag_training() || fft_busy() || sensors_is_calibrating() || cmd[5] != ':') {
            ok = false;
        } else if (len == 7 && cmd[6] >= '0' && cmd[6] < '0' + DANCE_SONGS) {
            choose(cmd[6] - '0');
        } else if ((len == 8 || len == 11) && (cmd[7] == '0' || cmd[7] == '1')) {
            if (len == 8 && (cmd[6] == 'F' || cmd[6] == 'R')) {
                choose(cmd[6] == 'F' ? FREILAUF : RETURN);
            } else if (len == 11 && cmd[6] == 'H' &&
                       (unsigned)(cmd[8]-'0') < 4 && (unsigned)(cmd[9]-'0') < 10 &&
                       (unsigned)(cmd[10]-'0') < 10) {
                unsigned n = (cmd[8]-'0')*100 + (cmd[9]-'0')*10 + cmd[10]-'0';
                if (n < 360) {
                    bearing = n;
                    choose(FACE);
                } else ok = false;
            } else ok = false;
            if (ok) quiet = cmd[7] == '1';
        } else ok = false;
    }
    unsigned index = song, state = atomic_get(&status);
    unsigned ms = state == PLAY ? k_uptime_get_32() - origin : 0;
    uint32_t start = origin;
    config = (song == FACE ? 2 * bearing : 0) + quiet;
    k_mutex_unlock(&lock);
    int n = index < FREILAUF ?
        snprintf(msg, sizeof(msg), "DANCE:%u,%u,%u,%u\r\n", index, state, ms, ok) :
        snprintf(msg, sizeof(msg), "DANCE:%u,%u,%u,%u,%u,%u\r\n", index, state, ms, ok, start, config);
    if (n > 0 && n < sizeof(msg))
        bt_nus_send(conn, msg, n);
    return true;
}
