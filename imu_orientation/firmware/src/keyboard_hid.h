/* SPDX-License-Identifier: Apache-2.0 */
#ifndef PROXI_KEYBOARD_HID_H
#define PROXI_KEYBOARD_HID_H
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

enum kb_action {
    KB_STOP = 1,
    KB_RECORD = 2,
    KB_VIEW = 4,
    KB_FORWARD = 8,
    KB_REVERSE = 16,
    KB_LEFT = 32,
    KB_RIGHT = 64,
    KB_FINE = 128,
    KB_RELEASE = 256,
    KB_LOST = 512
};
#define KB_DIRECTIONS (KB_FORWARD | KB_REVERSE | KB_LEFT | KB_RIGHT)
struct kb_keys {
    uint8_t held;
    bool driving;
    bool released;
};
/* Motor/main scheduling runs at 50 ms. Values are multiples of that tick.
 * A complete second read fits within the 30 s SMP timeout. */
#define KB_DIGIT_MS 1600U
#define KB_GAP_MS 300U
#define KB_PAUSE_MS 2500U
#define KB_STRIDE_MS (KB_DIGIT_MS + KB_GAP_MS)
#define KB_ROUND_MS (5U * KB_STRIDE_MS + KB_DIGIT_MS + KB_PAUSE_MS)
char kb_digit_at(uint32_t number, uint32_t elapsed_ms);
bool kb_match_name(const uint8_t *name, size_t length, bool shortened);
bool kb_report_id(const uint8_t *map, size_t size, uint8_t *id);
int kb_decode(struct kb_keys *state, const uint8_t *data, size_t len, uint8_t id);
#endif
