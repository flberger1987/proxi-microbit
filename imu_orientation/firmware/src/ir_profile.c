/* SPDX-License-Identifier: Apache-2.0
 * A curve is always transferred and committed for both channels together.
 * Version 2 supports full-range 1/8 mV tables and legacy 150 mV counts. */
#include "ir_profile.h"
#include <zephyr/kernel.h>
#include <zephyr/settings/settings.h>
#include <zephyr/sys/crc.h>
#include <string.h>
#include <stdio.h>
#include <stdlib.h>

#define IR_KEY "proxi/ir2"
struct legacy_set {
    uint8_t version, id, mask, reserved;
    uint16_t raw[IR_MODES][2][IR_NODES];
    uint32_t crc;
};
_Static_assert(sizeof(struct ir_curve) == 72, "IRFIT wire layout");
struct profile_set {
    uint8_t version, id, mask, reserved;
    struct ir_curve curves[IR_MODES];
    uint32_t crc;
};
static struct profile_set active = {.version = 2};
static struct k_spinlock profile_lock;
static atomic_t epoch;
static bool dirty;
static const uint16_t distances[] = {100, 180, 250, 350, 450, 550};

static bool valid_curve(const struct ir_curve *c)
{
    bool wide = c->first_mm != 0;
    if (wide ? (c->first_mm != 100 || c->last_mm < 400 || c->last_mm > 550) : c->last_mm != 0)
        return false;
    int n = wide ? IR_FIT_NODES : IR_NODES;
    for (int i = 0; i < 2; i++) {
        const uint16_t *r = c->raw[i];
        if (r[0] > (wide ? 28800 : 4095) || r[0] < r[n-1] + (wide ? 30 : 100) || !r[n-1])
            return false;
        for (int j = 1; j < n; j++)
            if (r[j - 1] < r[j] + (wide ? 1 : 3))
                return false;
    }
    return true;
}
void ir_profile_load(void)
{
    struct profile_set p = {.version = 2};
    ssize_t n = settings_load_one(IR_KEY, &p, sizeof(p));
    if (n == 0 || n == -ENOENT) {
        struct legacy_set old;
        if (settings_load_one("proxi/ir1", &old, sizeof(old)) != sizeof(old) || old.version != 1 ||
            old.crc != crc32_ieee((const uint8_t *)&old, offsetof(struct legacy_set, crc)))
            return;
        p.id = old.id;
        p.mask = old.mask;
        for (int i = 0; i < IR_MODES; ++i)
            for (int side = 0; side < 2; ++side)
                memcpy(p.curves[i].raw[side], old.raw[i][side], sizeof(old.raw[i][side]));
    } else if (n != sizeof(p) || p.version != 2 ||
               p.crc != crc32_ieee((const uint8_t *)&p, offsetof(struct profile_set, crc))) {
        return;
    }
    if (p.id >= IR_MODES || p.mask >= 16)
        return;
    for (int i = 0; i < IR_MODES; i++)
        if ((p.mask & (1 << i)) && !valid_curve(&p.curves[i]))
            return;
    k_spinlock_key_t key = k_spin_lock(&profile_lock);
    active = p;
    atomic_inc(&epoch);
    k_spin_unlock(&profile_lock, key);
}
void ir_profile_snapshot(struct ir_mode *m)
{
    k_spinlock_key_t key = k_spin_lock(&profile_lock);
    m->id = active.id;
    m->curve = active.curves[m->id];
    m->calibrated = !!(active.mask & (1 << m->id));
    m->settle_us = m->id & 1 ? 800 : 200;
    m->cycles = m->id & 2 ? 4 : 1;
    m->generation = (uint32_t)atomic_get(&epoch);
    k_spin_unlock(&profile_lock, key);
}
bool ir_profile_current(uint32_t g) { return g == (uint32_t)atomic_get(&epoch); }
uint16_t ir_calibrated_mm(const struct ir_curve *c, int side, uint16_t raw)
{
    const uint16_t *r = c->raw[side];
    if (c->first_mm) {
        if (raw >= r[0])
            return c->first_mm;
        for (int j = 1; j < IR_FIT_NODES; ++j) {
            if (raw < r[j])
                continue;
            uint32_t span = c->last_mm - c->first_mm;
            uint32_t width = r[j-1] - r[j];
            uint32_t pos = (j-1) * width + r[j-1] - raw;
            uint32_t div = (IR_FIT_NODES-1) * width;
            return c->first_mm + (pos * span + div/2) / div;
        }
        return c->last_mm;
    }
    if (raw >= r[0])
        return distances[0];
    for (int j = 1; j < IR_NODES; j++) {
        if (raw >= r[j])
            return distances[j - 1] + (uint32_t)(r[j - 1] - raw) *
                                          (distances[j] - distances[j - 1]) / (r[j - 1] - r[j]);
    }
    return distances[IR_NODES - 1];
}
static bool parse_curve(const char *text, struct ir_curve *c)
{
    memset(c, 0, sizeof(*c));
    for (int j = 0; j < 2 * IR_NODES; j++) {
        if (*text++ != ',' || *text < '0' || *text > '9')
            return false;
        char *end;
        unsigned long v = strtoul(text, &end, 10);
        if (v > 4095 || end - text > 4)
            return false;
        c->raw[j / IR_NODES][j % IR_NODES] = (uint16_t)v;
        text = end;
    }
    return !*text && valid_curve(c);
}
/* A single NUS write carries both channels. The checksum also binds the
 * selected pulse mode. A partial write can never activate half a pair. */
static uint32_t signature(unsigned id, const struct ir_curve *c)
{
    uint8_t mode = id;
    return crc32_ieee_update(crc32_ieee(&mode, 1), (const uint8_t *)c, sizeof(*c));
}

static bool hex_value(const char *s, unsigned n, uint32_t *out)
{
    uint32_t v = 0;
    while (n--) {
        char x = *s++;
        if (x >= '0' && x <= '9')
            v = v * 16 + x - '0';
        else if (x >= 'a' && x <= 'f')
            v = v * 16 + x - 'a' + 10;
        else
            return false;
    }
    *out = v;
    return true;
}

static bool read_fit(const char *s, struct profile_set *p)
{
    uint32_t v;
    if (strlen(s) != 155 || s[0] < '0' || s[0] > '3' || s[1] != ':' || s[146] != ':')
        return false;
    p->id = s[0] - '0';
    struct ir_curve *c = &p->curves[p->id];
    for (size_t i = 0; i < sizeof(*c); ++i) {
        if (!hex_value(s + 2 + i * 2, 2, &v))
            return false;
        ((uint8_t *)c)[i] = (uint8_t)v;
    }
    if (!c->first_mm || !hex_value(s + 147, 8, &v) || v != signature(p->id, c) || !valid_curve(c))
        return false;
    p->mask |= 1U << p->id;
    return true;
}

static K_MUTEX_DEFINE(writer);
int ir_profile_command(const char *cmd, bool idle, char *out, size_t cap)
{
    bool query = !strcmp(cmd, "IRCFG?");
    bool select = !strncmp(cmd, "IRMODE:", 7);
    bool set = !strncmp(cmd, "IRSET:", 6);
    bool reset = !strcmp(cmd, "IRRESET");
    bool save = !strcmp(cmd, "IRSAVE");
    bool info = !strcmp(cmd, "IRFIT?");
    bool fit = !strncmp(cmd, "IRFIT:", 6);
    bool keep = !strncmp(cmd, "IRKEEP:", 7);
    if (!(query || select || set || reset || save || info || fit || keep))
        return 0;
    if (!query && !info && !idle)
        return snprintf(out, cap, "IRERR:BUSY\r\n");
    k_mutex_lock(&writer, K_FOREVER);
    const char *error = NULL;
    /* Keep this copy off the Bluetooth receive thread's small stack. */
    static struct profile_set p;
    p = active;
    if (keep) {
        uint32_t crc;
        if (strlen(cmd) != 17 || cmd[7] != '0' + p.id || cmd[8] != ':' ||
            !p.curves[p.id].first_mm || !hex_value(cmd + 9, 8, &crc) ||
            crc != signature(p.id, &p.curves[p.id]))
            error = "CURVE";
        else
            save = true;
    }
    if (fit) {
        if (!read_fit(cmd + 6, &p))
            error = "CURVE";
    } else if (select) {
        if (cmd[7] < '0' || cmd[7] > '3' || cmd[8])
            error = "MODE";
        else
            p.id = cmd[7] - '0';
    } else if (set) {
        if (cmd[6] != '0' + p.id || !parse_curve(cmd + 7, &p.curves[p.id]))
            error = "CURVE";
        else
            p.mask |= 1u << p.id;
    } else if (reset) {
        p.mask &= ~(1u << p.id);
        memset(&p.curves[p.id], 0, sizeof(struct ir_curve));
    } else if (save && dirty) {
        p.crc = crc32_ieee((const uint8_t *)&p, offsetof(struct profile_set, crc));
        if (settings_save_one(IR_KEY, &p, sizeof(p)))
            error = "FLASH";
        else {
            static struct profile_set check;
            if (settings_load_one(IR_KEY, &check, sizeof(check)) != sizeof(check) ||
                memcmp(&p, &check, sizeof(p)))
                error = "FLASH";
            else
                dirty = false;
        }
    }
    if (!error && !save && !query && memcmp(&p, &active, offsetof(struct profile_set, crc))) {
        k_spinlock_key_t key = k_spin_lock(&profile_lock);
        active = p;
        atomic_inc(&epoch);
        dirty = true;
        k_spin_unlock(&profile_lock, key);
    }
    int n = error ? snprintf(out, cap, "IRERR:%s\r\n", error)
                  : snprintf(out, cap, "IRCFG:%u,%u,%u,%u\r\n", active.id, active.mask, dirty,
                             (unsigned)atomic_get(&epoch));
    if (!error && (info || fit || keep)) {
        const struct ir_curve *c = &active.curves[active.id];
        n = snprintf(out, cap, "IRFIT:%u,%u,%u,%08x,%u\r\n", active.id, c->first_mm,
                     c->last_mm, (unsigned)signature(active.id, c), dirty);
    }
    k_mutex_unlock(&writer);
    return n;
}
