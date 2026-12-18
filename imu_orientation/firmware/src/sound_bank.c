/* SPDX-License-Identifier: Apache-2.0 */
#include "sound_bank.h"
#include "dance.h"
#include <stddef.h>

/* Original monophonic gestures. Frequency glides, gate duration in 5 ms
 * ticks, level and vibrato depth. A zero-length segment ends a phrase. */
struct segment {
    uint16_t from, to;
    uint8_t ticks, level, warble;
};
#define REST(n) {0, 0, n, 0, 0}
#define TONE(f, n, v) {f, f, n, v, 0}
/* Terminated phrases need no fixed number of segments per sound. */
static const struct segment phrase_pairing_start[] = {
    {620, 980, 15, 85, 0},
    REST(4),
    {970, 1680, 20, 90, 0},
    REST(8),
    TONE(1568, 9, 65),
    {0},
};
static const struct segment phrase_connected[] = {
    TONE(784, 11, 88),
    TONE(1175, 12, 95),
    {1470, 1568, 23, 100, 18},
    REST(7),
    TONE(2349, 9, 60),
    {0},
};
static const struct segment phrase_disconnected[] = {
    {1568, 1175, 14, 92, 0},
    REST(4),
    {988, 523, 36, 82, 16},
    {0},
};
static const struct segment phrase_obstacle[] = {
    {1047, 1568, 11, 100, 0},
    REST(7),
    {1047, 1568, 11, 100, 0},
    REST(7),
    TONE(1047, 14, 100),
    {0},
};
static const struct segment phrase_button_press[] = {
    {1850, 980, 6, 74, 0},
    REST(2),
    TONE(1397, 5, 50),
    {0},
};
static const struct segment phrase_error[] = {
    TONE(784, 15, 100),
    REST(5),
    {740, 390, 40, 94, 44},
    {0},
};
static const struct segment phrase_chirp[] = {
    {710, 1250, 15, 95, 0},
    {1250, 880, 9, 80, 0},
    REST(8),
    {1030, 2100, 21, 100, 28},
    {2100, 1850, 10, 75, 15},
    REST(5),
    TONE(2489, 7, 60),
    {0},
};
static const struct segment phrase_trill[] = {
    TONE(659, 7, 95),
    TONE(988, 7, 88),
    TONE(1319, 8, 90),
    REST(5),
    TONE(1568, 8, 100),
    TONE(1319, 7, 90),
    TONE(988, 7, 87),
    REST(4),
    {784, 1976, 20, 98, 35},
    REST(4),
    TONE(1568, 10, 65),
    {0},
};
static const struct segment phrase_calibration_beep[] = {
    TONE(1568, 8, 62),
    {0},
};
static const struct segment phrase_calibration_done[] = {
    TONE(1047, 10, 82),
    TONE(1319, 10, 84),
    TONE(1568, 13, 91),
    REST(4),
    {1960, 2093, 36, 96, 23},
    REST(6),
    TONE(1568, 11, 66),
    {0},
};
static const struct segment phrase_startup[] = {
    {330, 660, 20, 80, 0},
    REST(4),
    TONE(784, 11, 88),
    TONE(988, 11, 91),
    TONE(1175, 18, 98),
    REST(6),
    {1320, 2093, 18, 100, 0},
    {2093, 1976, 22, 82, 19},
    {0},
};
static const struct segment *const bank[SOUND_COUNT] = {
    [SOUND_PAIRING_START] = phrase_pairing_start,
    [SOUND_CONNECTED] = phrase_connected,
    [SOUND_DISCONNECTED] = phrase_disconnected,
    [SOUND_OBSTACLE] = phrase_obstacle,
    [SOUND_BUTTON_PRESS] = phrase_button_press,
    [SOUND_ERROR] = phrase_error,
    [SOUND_CHIRP] = phrase_chirp,
    [SOUND_TRILL] = phrase_trill,
    [SOUND_CALIBRATION_BEEP] = phrase_calibration_beep,
    [SOUND_CALIBRATION_DONE] = phrase_calibration_done,
    [SOUND_STARTUP] = phrase_startup,
};

/* Each nibble is a sixteenth: 0 leaves room for the gearbox, 1..D are
 * melodic pitches, E a bright noise-like tick, F a falling kick. A walking
 * pulse is ±(16 + duration in 50 ms units). The two axes never overlap. */
enum { EYES, LEFT, RIGHT, WINK, SMILE, HEART, BASS, UP, DOWN, STAR,
       SPIN1, SPIN2, SPIN3, SPIN4, BOLT, WAVE, EQ, NOTE, RING, CHECKER };
#define GO(t) (DANCE_WALK + (t))
#define BACK(t) (-GO(t))
/* The second track mirrors the first four bars of movement in reverse.
 * Adjacent targets are kept close so even the quiet profile can settle. */
const int8_t dance_floor[52] = {
    /* Freilauf: count-in, theme, motor solo, chorus, resolution. */
    DANCE_REST, DANCE_REST,  9, 0,
    -9, 0, DANCE_PAIR, 0,  9, 0, -9, 0,
    DANCE_PAIR, 0, 9, 0,
    DANCE_PAIR, DANCE_REST, -9, 0,
    9, 0, DANCE_PAIR, 0, -9, 0, DANCE_PAIR, 0,
    9, 0, -9, 0, DANCE_PAIR, 0, 0, DANCE_REST,
    /* Kehrtwende: two mirrored excursions and a return to the start. */
    DANCE_REST, 10, 20, DANCE_PAIR, 10, 0, DANCE_PAIR, 0,
    -10, -20, DANCE_PAIR, -10, 0, DANCE_PAIR, 0, DANCE_REST
};
const struct dance_score dances[DANCE_SONGS] = {
    /* Pendel. D minor call, answer, breakdown, reprise. */
    {600, 32, {
        { 0,EYES,0x3568}, {-5,LEFT,0x0105}, { 5,RIGHT,0x0308}, { 0,WINK,0x6078},
        {-4,LEFT,0x0256}, { 4,RIGHT,0x0378}, {-3,LEFT,0x0689}, { 3,RIGHT,0x0800},
        { 6,RIGHT,0x009a},{-6,LEFT,0x0056}, { 4,RIGHT,0x07a8}, {-4,LEFT,0x0560},
        { 0,NOTE,0xf568}, {-5,LEFT,0x0307}, { 5,RIGHT,0x089b}, { 0,SMILE,0xa008},
        {-3,LEFT,0x000e}, {-3,LEFT,0x0000}, { 3,RIGHT,0x000e}, { 3,RIGHT,0x0000},
        { 0,EQ,0x1020},   { 0,EQ,0x3056},   {-6,WAVE,0x0078}, { 6,WAVE,0x009a},
        { 0,EYES,0xf568}, {-6,LEFT,0x0053}, { 6,RIGHT,0x008a}, { 0,WINK,0xbca8},
        { 4,RIGHT,0x079a},{-4,LEFT,0x0865}, { 0,STAR,0x68ab},  { 0,HEART,0xa050}
    }},
    /* Doppelbeat. E minor bass, double hits, forward accents and a drum break. */
    {500, 40, {
        { 0,BASS,0x5086}, {-4,LEFT,0x0400}, {-4,LEFT,0x0585}, { 0,UP,0x6070},
        { 4,RIGHT,0x0065},{ 4,RIGHT,0x0480},{GO(6),UP,0x0009}, { 0,EQ,0x8650},
        {BACK(6),DOWN,0x0008},{-5,LEFT,0x0029}, { 5,RIGHT,0x0038}, {-5,LEFT,0x0056},
        { 0,BASS,0xf1e8}, { 5,RIGHT,0x001b},{ 0,BOLT,0x3e68}, { 0,NOTE,0xa085},
        {-5,LEFT,0x0001},{-4,LEFT,0x00e0}, { 5,RIGHT,0x0001},{ 4,RIGHT,0x00e0},
        { 0,CHECKER,0xf01e},{0,BASS,0x1ef0},{ 0,CHECKER,0xf0ff},{0,EQ,0x5e78},
        {-4,LEFT,0x05a0},{ 4,RIGHT,0x08b0},{GO(6),UP,0x000c}, { 0,STAR,0xda98},
        {BACK(6),DOWN,0x0007},{ 5,RIGHT,0x00e8},{-5,LEFT,0x0026},{-5,LEFT,0x00e5},
        { 0,BASS,0xf105}, {-5,LEFT,0x0018}, { 5,RIGHT,0x00e9}, { 5,RIGHT,0x001a},
        { 4,RIGHT,0x08b0},{-4,LEFT,0x06a0}, { 0,EQ,0xf5e8}, { 0,HEART,0xa051}
    }},
    /* Orbit. 420 ms per beat, close to the observed 2.36 Hz loaded motion.
     * Chord ladders climb, change direction and resolve to C. */
    {420, 48, {
        { 0,STAR,0x1568}, { 3,SPIN1,0x068a}, { 5,SPIN2,0x008b}, { 3,SPIN3,0x0a85},
        { 0,SPIN4,0x2579},{-3,SPIN4,0x079c},{-5,SPIN3,0x009a},{-3,SPIN2,0x0852},
        {GO(5),UP,0x0008},{ 0,RING,0x3568}, {BACK(5),DOWN,0x000b},{-4,SPIN2,0x0ba8},
        { 4,SPIN3,0x09ac},{-4,SPIN4,0x0ca9},{ 0,STAR,0x68ad},{0,NOTE,0xdba8},
        {-4,SPIN4,0x0086},{-4,SPIN3,0x0065},{-4,SPIN2,0x0053},{ 4,SPIN1,0x0068},
        { 4,SPIN1,0x0053},{ 4,SPIN2,0x0065},{ 4,SPIN3,0x0086},{ 0,SPIN4,0x9acd},
        { 0,RING,0xf000}, {-3,SPIN3,0x0000},{ 3,SPIN1,0x000e},{ 0,RING,0x5000},
        { 3,SPIN1,0x0000},{-3,SPIN3,0x000e},{ 0,BOLT,0x1535},{GO(5),UP,0x000b},
        { 0,RING,0xd68a},{BACK(5),DOWN,0x0008},{ 4,SPIN2,0x0b79},{ 4,SPIN3,0x0c8a},
        { 0,SPIN4,0xdb98},{-4,SPIN4,0x0a85},{-4,SPIN3,0x0975},{-4,SPIN2,0x0863},
        { 0,STAR,0x1568}, { 5,WAVE,0x00ad}, {-5,WAVE,0x00ba}, { 4,SPIN1,0x0a68},
        {-4,SPIN4,0x08ab},{ 4,SPIN1,0x0dba},{ 0,STAR,0x8653},{ 0,SMILE,0x1058}
    }}
};
#undef BACK
#undef GO

#define LED(a,b,c,d,e) (((a)<<20)|((b)<<15)|((c)<<10)|((d)<<5)|(e))
uint32_t dance_lights(unsigned icon, unsigned half)
{
    static const uint32_t lights[][2] = {
        {LED(0,27,27,0,14), LED(0,18,18,0,14)},
        {LED(0,18,18,0,14), LED(0,18,18,0,28)},
        {LED(0,9,9,0,14), LED(0,9,9,0,7)},
        {LED(0,19,16,0,14), LED(0,17,17,0,14)},
        {LED(10,0,17,17,14), LED(10,0,17,14,0)},
        {LED(10,31,31,14,4), LED(0,10,14,4,0)},
        {LED(4,14,31,14,4), LED(0,4,14,4,0)},
        {LED(4,14,21,4,4), LED(14,21,4,4,0)},
        {LED(4,4,21,14,4), LED(0,4,4,21,14)},
        {LED(4,4,31,4,4), LED(17,10,4,10,17)},
        {LED(12,2,4,0,0), LED(6,1,5,0,0)},
        {LED(0,1,5,2,0), LED(0,0,5,1,6)},
        {LED(0,0,4,8,6), LED(0,0,20,16,12)},
        {LED(0,8,20,16,0), LED(12,16,20,0,0)},
        {LED(2,6,31,12,8), LED(4,12,31,6,4)},
        {LED(0,8,21,2,0), LED(0,2,21,8,0)},
        {LED(0,4,5,21,31), LED(16,18,26,27,31)},
        {LED(6,5,4,28,28), LED(12,10,8,24,24)},
        {LED(0,14,10,14,0), LED(14,17,17,17,14)},
        {LED(17,10,4,10,17), LED(4,10,17,10,4)}
    };
    return icon < sizeof(lights)/sizeof(lights[0]) ? lights[icon][half & 1] : 0;
}
#undef LED

static bool dance_tone(unsigned id, unsigned tick, unsigned volume, uint16_t *hz, uint16_t *duty)
{
    static const uint16_t pitch[3][13] = {
        {294,392,440,523,587,698,784,880,1047,1175,1397,1319,1568},
        {330,392,440,494,659,784,880,988,1175,1319,1568,1760,1976},
        {262,349,392,440,523,659,784,1047,1175,1319,1568,1760,2093}
    };
    unsigned song = id / DANCE_BEATS, index = id % DANCE_BEATS;
    if (song >= DANCE_SONGS || index >= dances[song].count)
        return false;
    const struct dance_beat *beat = &dances[song].beat[index];
    unsigned unit = dances[song].period / (4 * SOUND_TICK_MS);
    if (tick >= 4 * unit - 4)
        return false;
    unsigned sub = tick / unit, t = tick % unit;
    unsigned note = (beat->phrase >> (12 - sub*4)) & 15;
    /* Respond to the actual motor strike on the last sixteenth. These notes
     * fold peaks from the four unloaded recordings into the lead register.
     * Retain fully unaccompanied beats and the zero-volume setting. */
    bool echo = beat->pulse && beat->phrase && sub == 3 &&
                (beat->pulse >= DANCE_WALK || beat->pulse <= -DANCE_WALK ||
                 (index & 3U) == 1 || note == 14);
    bool solo = song == 1 && index >= 20 && index < 24 && sub == 2;
    if ((!note && !echo && !solo) || !volume || t >= unit-4)
        return true;
    unsigned f;
    if (solo) {
        /* Long powered, unloaded take: 3133 Hz / 4 and 1636 Hz / 2. */
        f = index & 1 ? 818 : 783;
    } else if (echo) {
        if (beat->pulse >= DANCE_WALK)
            f = 853;   /* Forward: 1706 / 2 */
        else if (beat->pulse <= -DANCE_WALK)
            f = 526;   /* Reverse: 2104 / 4 */
        else
            f = beat->pulse < 0 ? 448 : 907; /* Left: 3585 / 8, right: 3629 / 4 */
    } else if (note == 15)
        f = 230 + 950 / (1 + t);
    else if (note == 14)
        f = 1550 + (t * 977) % 1200;
    else {
        f = pitch[song][note-1];
        /* A quick scoop into the lead note, then a short vibrato. */
        if (song == 0)
            f = t < 3 ? f * (13+t) / 16 : f + (t % 6 < 3 ? 9 : -9);
    }
    unsigned remaining = unit - 4 - t;
    unsigned level = volume * (note == 14 ? 48 : (sub ? 81 : 95)) / 100;
    /* Keep the high-frequency gear noise audible during the first half-beat. */
    if (beat->pulse && sub < 2)
        level = level * 2 / 3;
    *hz = f;
    *duty = (level * level / 20) * remaining / (unit - 4);
    return true;
}

/* Two complete 120 BPM arrangements. Each byte packs two sixteenths.
 * 0 means rest. E and F are percussion. The player runs on PWM1 at 5 ms
 * resolution, independent of BLE, the motor thread and bar corrections. */
static bool floor_tone(unsigned id, unsigned tick, unsigned volume, uint16_t *hz, uint16_t *duty)
{
    static const uint16_t pitch[2][13] = {
        {330,392,440,494,523,587,659,740,784,880,988,1175,1319},
        {294,349,440,494,523,587,659,698,784,880,932,1047,1109}
    };
    static const uint16_t motifs[][4] = {
        {0xf000,0xe000,0xf000,0xe00e}, {0x1070,0x4090,0x10b0,0x9070},
        {0x70b9,0x0400,0x07b7,0x90a0}, {0x9007,0x0500,0x4507,0x0907},
        {0x60b0,0xc006,0x0b0a,0x9060}, {0x800a,0x0070,0x6000,0x3040},
        {0x10e4,0x7090,0x10e7,0x90b0}, {0x30a0,0x50c0,0x7040,0x9090},
        {0x10e0,0x40e0,0x60e0,0x90e0}, {0xf04e,0xf07e,0xf9eb,0xfcef},
        {0x70b9,0x040e,0x07b7,0x9ca0}, {0x907b,0x5070,0x4579,0x0b07},
        {0x70b0,0x9030,0x6070,0x4090}, {0x1479,0xbcdb,0x9070,0x1000},
        {0x1056,0x8030,0x16a8,0x5070}, {0xa00c,0x6000,0x0080,0x0700},
        {0x6000,0x00c0,0xb00a,0x0800}, {0x0900,0xb000,0x6000,0x8007},
        {0x7000,0x0d00,0xa006,0x0070}, {0x0700,0x0800,0x0600,0xc00a},
        {0x0080,0xa00b,0x0c00,0x0060}, {0x7080,0x0060,0x00b0,0x0090},
        {0x7006,0x00a0,0x0d00,0x0007}, {0x138a,0xc860,0x3060,0x1000}
    };
    static const uint8_t order[] = {
        0,1,6,9, 2,3,4,5, 10,11,4,5, 6,3,7,9, 8,0,8,9,
        10,11,4,5, 2,3,4,5, 7,3,12,9, 10,11,5,13,
        14,15,16,16,17,18,15,18, 19,20,20,21,22,22,19,23
    };
    if (id > 1 || tick >= (id ? 6500U : 14630U))
        return false;
    unsigned bar = tick / 400U;
    unsigned pos = tick / 25U;
    unsigned t = tick % 25U;
    unsigned note = bar >= (id ? 16U : 36U) ? (tick % 400U < 25 ? (id ? 6 : 7) : 0) :
        (motifs[order[bar + (id ? 36 : 0)]][(pos / 4) & 3] >> (12 - 4 * (pos & 3))) & 15;
    if (volume && note && t < 22) {
        *hz = note == 15 ? 270 + 900/(t+1) : note == 14 ? 1500 + (t*977)%1100 : pitch[id][note-1];
        *duty = volume*volume/20 * (22-t) / (note==14 ? 48 : 22);
    }
    return true;
}

bool sound_frame(unsigned event, unsigned tick, unsigned volume, uint16_t *hz, uint16_t *duty)
{
    *hz = *duty = 0;
    if (event >= FLOOR_EVENT && volume <= 100)
        return floor_tone(event - FLOOR_EVENT, tick, volume, hz, duty);
    if (event >= DANCE_EVENT && volume <= 100)
        return dance_tone(event - DANCE_EVENT, tick, volume, hz, duty);
    if (event == 0 || event >= SOUND_COUNT || volume > 100)
        return false;
    for (const struct segment *s = bank[event]; s && s->ticks; ++s) {
        if (tick >= s->ticks) {
            tick -= s->ticks;
            continue;
        }
        if (!s->from || !volume)
            return true;
        static const int8_t wave[] = {0, 1, 2, 1, 0, -1, -2, -1};
        int f = s->from + ((int)s->to - (int)s->from) * (int)tick / (s->ticks - 1);
        *hz = f + wave[tick % 8] * s->warble / 2;
        unsigned level = volume * s->level / 100;
        if (tick == 0)
            level = level * 3 / 4;
        if (s->ticks - tick <= 3)
            level = level * (s->ticks - tick) / 4;
        *duty = (level * level + 10) / 20; /* max 500 = 50%, no DC-only drive */
        return true;
    }
    return false;
}
