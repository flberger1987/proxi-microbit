/* SPDX-License-Identifier: Apache-2.0 */
/* BLE HID gamepad reports. Choose the layout per connection, never from stick positions. */
#include "hid_parser.h"

#include <errno.h>
#include <string.h>

#define STICK_CENTER_16BIT 32768
#define MIN_REPORT_LEN_DUALSENSE 10

enum controller_type hid_controller_name(const uint8_t *name, size_t len, bool shortened)
{
    static const struct {
        const char *name;
        enum controller_type type;
    } targets[] = {
        { "Xbox Wireless Controller", CONTROLLER_XBOX },
        { "Xbox Elite Wireless Controller", CONTROLLER_XBOX },
        { "Xbox Elite Wireless Controller Series 2", CONTROLLER_XBOX },
        { "Xbox Adaptive Controller", CONTROLLER_XBOX },
        { "DualSense Wireless Controller", CONTROLLER_DUALSENSE },
        { "Wireless Controller", CONTROLLER_DUALSENSE },
        { "DualSense", CONTROLLER_DUALSENSE },
    };
    if (!name || len < 4) return CONTROLLER_UNKNOWN;
    for (size_t i = 0; i < sizeof(targets) / sizeof(targets[0]); ++i) {
        size_t full = strlen(targets[i].name);
        if ((len == full || (shortened && targets[i].type == CONTROLLER_XBOX && len < full))
            && !memcmp(name, targets[i].name, len)) {
            return targets[i].type;
        }
    }
    return CONTROLLER_UNKNOWN;
}

bool hid_report_reference_matches(enum controller_type type, const uint8_t *ref, size_t len)
{
    /* The descriptor contains report ID followed by report type (1 = input). */
    return ref && len == 2 && ref[1] == 1 &&
           (type == CONTROLLER_DUALSENSE || (type == CONTROLLER_XBOX && ref[0] == 1));
}

static inline uint16_t read_le16u(const uint8_t *data)
{
    return (uint16_t)data[0] | ((uint16_t)data[1] << 8);
}

/**
 * Convert 8-bit unsigned stick value to signed 16-bit
 * Input: 0-255 (center=128)
 * Output: -32768 to 32767
 */
static inline int16_t stick_8bit_to_signed(uint8_t val)
{
    return val < 128 ? ((int)val - 128) * 256 : ((int)val - 128) * 32767 / 127;
}

/**
 * Parse PS5 DualSense HID report
 */
static int parse_dualsense_report(const uint8_t *data, uint16_t len, struct xbox_input *input)
{
    const uint8_t *p = data;

    /* Skip report ID if present */
    if (len > MIN_REPORT_LEN_DUALSENSE && data[0] == 0x01) {
        p = data + 1;
        len--;
    }

    if (len < MIN_REPORT_LEN_DUALSENSE) {
        return -EINVAL;
    }

    /* Parse 8-bit sticks and convert to signed 16-bit */
    input->left_stick_x = stick_8bit_to_signed(p[0]);
    input->left_stick_y = stick_8bit_to_signed(p[1]);
    input->right_stick_x = stick_8bit_to_signed(p[2]);
    input->right_stick_y = stick_8bit_to_signed(p[3]);

    /* Parse 8-bit triggers (0-255) - scale to 0-1023 for compatibility */
    input->left_trigger = (uint16_t)p[4] * 4;   /* Scale 0-255 to 0-1020 */
    input->right_trigger = (uint16_t)p[5] * 4;

    /* Parse buttons */
    if (len >= 9) {
        /* Byte 7: D-pad (bits 0-3) + face buttons (bits 4-7) */
        input->dpad = p[7] & 0x0F;

        /* Map DualSense buttons to our generic format:
         * Byte 7 bits 4-7: Square, Cross, Circle, Triangle
         * Byte 8 bits 0-7: L1, R1, L2, R2, Share, Options, L3, R3
         * Cross = A, Circle = B, Square = X, Triangle = Y
         */
        uint16_t buttons = 0;
        if (p[7] & 0x20) buttons |= XBOX_BTN_A;      /* Cross */
        if (p[7] & 0x40) buttons |= XBOX_BTN_B;      /* Circle */
        if (p[7] & 0x10) buttons |= XBOX_BTN_X;      /* Square */
        if (p[7] & 0x80) buttons |= XBOX_BTN_Y;      /* Triangle */

        if (len >= 10) {
            if (p[8] & 0x01) buttons |= XBOX_BTN_LB;    /* L1 */
            if (p[8] & 0x02) buttons |= XBOX_BTN_RB;    /* R1 */
            if (p[8] & 0x10) buttons |= XBOX_BTN_VIEW;  /* Share */
            if (p[8] & 0x20) buttons |= XBOX_BTN_MENU;  /* Options */
            if (p[8] & 0x40) buttons |= XBOX_BTN_LSTICK; /* L3 */
            if (p[8] & 0x80) buttons |= XBOX_BTN_RSTICK; /* R3 */
        }
        if (len >= 11) {
            if (p[9] & 0x01) buttons |= XBOX_BTN_XBOX;  /* PS button */
        }

        input->buttons = buttons;
    }

    return 0;
}

/**
 * Parse Xbox controller HID report
 *
 * Xbox Wireless Controller BLE HID Report (16 bytes, no report ID):
 * Byte  0-1:  Left Stick X  (16-bit LE, center=32768)
 * Byte  2-3:  Left Stick Y  (16-bit LE)
 * Byte  4-5:  Right Stick X (16-bit LE)
 * Byte  6-7:  Right Stick Y (16-bit LE)
 * Byte  8-9:  Left Trigger  (10-bit, little-endian)
 * Byte 10-11: Right Trigger (10-bit, little-endian)
 * Byte 12:    D-Pad (hat switch: 0=neutral, 1=up, ..., 8=up-left)
 * Byte 13:    Buttons Low  (A=0x01, B=0x02, X=0x08, Y=0x10, LB=0x40, RB=0x80)
 * Byte 14:    Buttons High (View=0x04, Menu=0x08, L3=0x20, R3=0x40)
 * Byte 15:    Share (bit 0 on Series controllers)
 */
static int parse_xbox_report(const uint8_t *data, uint16_t len, struct xbox_input *input)
{
    const uint8_t *p = data;

    /* HOGP normally omits the ID. Never strip a stick low byte of 0x01. */
    if (len == 17 && data[0] == 1) {
        ++p;
        --len;
    }
    if (len != 16 || p[12] > XBOX_DPAD_UP_LEFT ||
        (p[9] & 0xfc) || (p[11] & 0xfc)) {
        return -EINVAL;
    }

    /* Parse sticks - UNSIGNED 16-bit, convert to signed */
    uint16_t lx_raw = read_le16u(p + 0);
    uint16_t ly_raw = read_le16u(p + 2);
    uint16_t rx_raw = read_le16u(p + 4);
    uint16_t ry_raw = read_le16u(p + 6);

    input->left_stick_x = (int16_t)(lx_raw - STICK_CENTER_16BIT);
    input->left_stick_y = (int16_t)(ly_raw - STICK_CENTER_16BIT);
    input->right_stick_x = (int16_t)(rx_raw - STICK_CENTER_16BIT);
    input->right_stick_y = (int16_t)(ry_raw - STICK_CENTER_16BIT);

    /* Parse triggers - 10-bit values in bytes 8-11 */
    input->left_trigger = read_le16u(p + 8) & 0x03FF;
    input->right_trigger = read_le16u(p + 10) & 0x03FF;

    /* Parse D-Pad (byte 12) - hat switch */
    input->dpad = p[12];

    /* Parse buttons (bytes 13-15) and remap to our XBOX_BTN_* masks */
    uint8_t btn_lo = p[13];  /* A, B, X, Y, LB, RB */
    uint8_t btn_hi = p[14];  /* View, Menu, L3, R3 */

    uint16_t buttons = 0;

    /* Byte 13: Face buttons and bumpers */
    if (btn_lo & 0x01) buttons |= XBOX_BTN_A;       /* A */
    if (btn_lo & 0x02) buttons |= XBOX_BTN_B;       /* B */
    if (btn_lo & 0x08) buttons |= XBOX_BTN_X;       /* X */
    if (btn_lo & 0x10) buttons |= XBOX_BTN_Y;       /* Y */
    if (btn_lo & 0x40) buttons |= XBOX_BTN_LB;      /* LB */
    if (btn_lo & 0x80) buttons |= XBOX_BTN_RB;      /* RB */

    /* Byte 14: Menu buttons, stick clicks, and Xbox button */
    if (btn_hi & 0x04) buttons |= XBOX_BTN_VIEW;   /* View (back) */
    if (btn_hi & 0x08) buttons |= XBOX_BTN_MENU;   /* Menu (start) */
    if (btn_hi & 0x10) buttons |= XBOX_BTN_XBOX;   /* Xbox button */
    if (btn_hi & 0x20) buttons |= XBOX_BTN_LSTICK; /* Left stick click */
    if (btn_hi & 0x40) buttons |= XBOX_BTN_RSTICK; /* Right stick click */

    if (p[15] & 0x01) buttons |= XBOX_BTN_SHARE;

    input->buttons = buttons;

    return 0;
}

/* ============================================================================
 * Public API
 * ============================================================================ */

int hid_parse_report(enum controller_type type, const uint8_t *data,
                     uint16_t len, struct xbox_input *input)
{
    if (!data || !input || !len) return -EINVAL;
    memset(input, 0, sizeof(*input));
    switch (type) {
    case CONTROLLER_XBOX:
        return parse_xbox_report(data, len, input);
    case CONTROLLER_DUALSENSE:
        return parse_dualsense_report(data, len, input);
    default:
        return -EINVAL;
    }
}

int16_t hid_apply_deadzone(int16_t value, int16_t deadzone)
{
    if (value > deadzone) {
        /* Rescale from deadzone to max */
        return (int16_t)(((int32_t)(value - deadzone) * 32767) / (32767 - deadzone));
    } else if (value < -deadzone) {
        /* Rescale from -deadzone to min */
        return (int16_t)(((int32_t)(value + deadzone) * 32767) / (32767 - deadzone));
    }
    return 0;
}

void hid_input_to_motor_cmd(const struct xbox_input *input, struct motor_cmd *cmd)
{
    if (!input || !cmd) {
        return;
    }

    /* Apply deadzone to sticks */
    int16_t left_y = hid_apply_deadzone(input->left_stick_y, HID_DEFAULT_DEADZONE);
    int16_t right_y = hid_apply_deadzone(input->right_stick_y, HID_DEFAULT_DEADZONE);

    /*
     * Control mapping (Proxi Robot):
     * - Left stick Y  → Forward/backward (linear velocity)
     * - Right stick Y → Also forward/backward (can use either)
     * - L2 trigger    → Turn LEFT (angular velocity negative)
     * - R2 trigger    → Turn RIGHT (angular velocity positive)
     *
     * Note: Y-axis is typically inverted on controllers (up = negative value)
     */

    /* Use the left stick when both are active */
    int32_t linear;
    if (left_y != 0 || right_y == 0) {
        linear = -left_y;  /* Invert Y axis: push up = forward */
    } else {
        linear = -right_y;
    }

    /* Scale from stick range (-32768 to 32767) to motor range (-100 to 100) */
    linear = (linear * 100) / 32767;

    /*
     * Triggers for rotation:
     * - L2 (left trigger)  → Turn LEFT  (negative angular)
     * - R2 (right trigger) → Turn RIGHT (positive angular)
     * Triggers are 0-1023 (or 0-255 for some controllers)
     */
    int32_t angular = 0;

    /* Both parsers provide 10-bit trigger values */
    int32_t lt = input->left_trigger;
    int32_t rt = input->right_trigger;

    /* Apply trigger threshold */
    if (lt > HID_TRIGGER_THRESHOLD || rt > HID_TRIGGER_THRESHOLD) {
        /* L2 = turn left (negative), R2 = turn right (positive) */
        int32_t turn_left = (lt > HID_TRIGGER_THRESHOLD) ? lt : 0;
        int32_t turn_right = (rt > HID_TRIGGER_THRESHOLD) ? rt : 0;

        /* Scale triggers to -100 to +100 range */
        angular = ((turn_right - turn_left) * 100) / 1023;
    }

    /* Clamp to valid range */
    if (linear > 100) linear = 100;
    if (linear < -100) linear = -100;
    if (angular > 100) angular = 100;
    if (angular < -100) angular = -100;

    cmd->linear = (int16_t)linear;
    cmd->angular = (int16_t)angular;
    cmd->emergency_stop = false;

    /* Emergency stop: Press both bumpers (L1+R1) or both stick buttons (L3+R3) */
    if ((input->buttons & (XBOX_BTN_LB | XBOX_BTN_RB)) == (XBOX_BTN_LB | XBOX_BTN_RB)) {
        cmd->emergency_stop = true;
    }
    if ((input->buttons & (XBOX_BTN_LSTICK | XBOX_BTN_RSTICK)) == (XBOX_BTN_LSTICK | XBOX_BTN_RSTICK)) {
        cmd->emergency_stop = true;
    }
}
