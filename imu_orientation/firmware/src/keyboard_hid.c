/* SPDX-License-Identifier: Apache-2.0
 * Recognize only the selected product and a small set of robot controls.
 * No general keyboard history is retained. */
#include "keyboard_hid.h"
#include <errno.h>
#include <string.h>

bool kb_match_name(const uint8_t *name, size_t length, bool shortened)
{
    char compact[32];
    size_t n = 0;
    for (size_t j = 0; j < length; ++j) {
        uint8_t c = name[j];
        if (c == ' ' || c == '-' || c == '_')
            continue;
        if (!c || n + 1 >= sizeof(compact))
            return false;
        compact[n++] = c >= 'a' && c <= 'z' ? c - 32 : c;
    }
    compact[n] = 0;
    const char *model = !strncmp(compact, "CHERRY", 6) ? compact + 6 : compact;
    if (shortened && strlen(model) >= 6 && !strncmp("KW7100MINIBT", model, strlen(model)))
        return true;
    return !strcmp(model, "KW7100MINIBT") || !strcmp(model, "KW7100MINI");
}

/* Report protocol. Only accept keyboard application collections with
 * one modifier byte, a reserved byte and a byte-aligned 6-key array. Never
 * interpret consumer, vendor or mouse reports as keyboard controls. */
bool kb_report_id(const uint8_t *map, size_t size, uint8_t *id)
{
    uint32_t page = 0, usage = 0, count = 0, bits = 0, rid = 0;
    unsigned depth = 0, offset = 0;
    bool keyboard = false, modifier = false;
    for (size_t i = 0; i < size;) {
        uint8_t tag = map[i++];
        if (tag == 0xfe)
            return false;
        size_t n = tag & 3;
        if (n == 3)
            n = 4;
        if (n > size - i)
            return false;
        uint32_t value = 0;
        for (size_t j = 0; j < n; j++)
            value |= (uint32_t)map[i++] << (8 * j);
        switch (tag & 0xfc) {
        case 0x04:
            page = value;
            break;
        case 0x08:
            usage = value;
            break;
        case 0x74:
            bits = value;
            break;
        case 0x84:
            if (!value || value > 255)
                return false;
            rid = value;
            offset = 0;
            modifier = false;
            break;
        case 0x94:
            count = value;
            break;
        case 0xa0:
            if (!depth) {
                keyboard = value == 1 && page == 1 && usage == 6;
                offset = 0;
                modifier = false;
            }
            depth++;
            usage = 0;
            break;
        case 0xc0:
            if (!depth)
                return false;
            if (!--depth)
                keyboard = false;
            break;
        case 0x80:
            if (keyboard) {
                if (bits > 32 || count > 256)
                    return false;
                if (offset == 0 && page == 7 && bits == 1 && count == 8 && (value & 3) == 2)
                    modifier = true;
                if (offset == 16 && page == 7 && modifier && bits == 8 && count == 6 &&
                    !(value & 3)) {
                    *id = (uint8_t)rid;
                    return true;
                }
                offset += count * bits;
            }
            usage = 0;
            break;
        }
    }
    return false;
}

int kb_decode(struct kb_keys *s, const uint8_t *p, size_t n, uint8_t id)
{
    if (n == 9 && id && p[0] == id) {
        p++;
        n--;
    }
    if (n != 8 || p[1])
        return -EINVAL;
    uint8_t mask = 0;
    bool cmd = !!(p[0] & 0x88), fine = !!(p[0] & 0x44), other = false;
    for (int i = 2; i < 8; i++) {
        switch (p[i]) {
        case 0:
            break;
        case 1:
        case 2:
        case 3:
            return -EINVAL;
        case 0x29:
        case 0x2c:
            mask |= KB_STOP;
            break;
        case 0x52:
        case 0x14:
        case 0x1a:
            mask |= KB_FORWARD;
            break; /* up, Q, W */
        case 0x51:
        case 0x16:
            mask |= KB_REVERSE;
            break; /* down, S */
        case 0x50:
        case 0x04:
            mask |= KB_LEFT;
            break; /* left, A */
        case 0x4f:
        case 0x07:
            mask |= KB_RIGHT;
            break; /* right, D */
        case 0x3e:
            mask |= KB_RECORD;
            break;
        case 0x3f:
            mask |= KB_VIEW;
            break;
        case 0x15:
            if (cmd)
                mask |= KB_RECORD;
            else
                other = true;
            break; /* Cmd + R */
        case 0x2b:
            if (cmd)
                mask |= KB_VIEW;
            else
                other = true;
            break; /* Cmd + Tab */
        default:
            other = true;
            break;
        }
    }
    uint8_t edge = mask & ~s->held;
    bool moving = s->driving;
    s->held = mask;
    s->driving = false;
    if (mask & KB_STOP) {
        s->released = false;
        return edge & KB_STOP;
    }
    if (!mask && !other) {
        s->released = true;
        return moving ? KB_RELEASE : 0;
    }
    /* No latent command after a chord, a stop or a direction reversal. */
    if (other || (mask & (mask - 1)) || (p[0] & 0x33) || (mask & KB_DIRECTIONS && cmd)) {
        s->released = false;
        return moving ? KB_RELEASE : 0;
    }
    if (mask & KB_DIRECTIONS) {
        if (moving && !edge) {
            s->driving = true;
            return 0;
        }
        if (!s->released || moving || !edge)
            return moving ? KB_RELEASE : 0;
        s->released = false;
        s->driving = true;
        return mask | (fine ? KB_FINE : 0);
    }
    if (moving)
        return KB_RELEASE;
    if (!s->released || fine)
        return 0;
    return edge;
}

char kb_digit_at(uint32_t number, uint32_t elapsed_ms)
{
    static const uint32_t place[6] = {100000, 10000, 1000, 100, 10, 1};
    uint32_t t = elapsed_ms % KB_ROUND_MS;
    unsigned i = t / KB_STRIDE_MS;
    if (number > 999999 || i >= 6 || t % KB_STRIDE_MS >= KB_DIGIT_MS)
        return ' ';
    return (char)('0' + number / place[i] % 10U);
}
