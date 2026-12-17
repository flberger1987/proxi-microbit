/*
 * SPDX-License-Identifier: Apache-2.0
 * HID Parser - Xbox Controller Input Parsing
 *
 * Parses HID reports from Xbox Wireless Controller into
 * structured input data.
 */

#ifndef HID_PARSER_H
#define HID_PARSER_H

#include "robot_state.h"
#include <stddef.h>
#include <stdint.h>
#include <stdbool.h>

/* Stable values also used in the controller registry in settings. */
enum controller_type {
    CONTROLLER_UNKNOWN = 0,
    CONTROLLER_XBOX = 1,
    CONTROLLER_DUALSENSE = 2,
};

enum controller_type hid_controller_name(const uint8_t *name, size_t len, bool shortened);
bool hid_report_reference_matches(enum controller_type type, const uint8_t *ref, size_t len);
int hid_parse_report(enum controller_type type, const uint8_t *data,
                     uint16_t len, struct xbox_input *input);

/**
 * Convert Xbox input to motor command
 *
 * @param input Parsed Xbox input
 * @param cmd Output motor command
 */
void hid_input_to_motor_cmd(const struct xbox_input *input, struct motor_cmd *cmd);

/**
 * Get deadzone-adjusted stick value
 * Returns 0 for values within deadzone
 *
 * @param value Raw stick value (-32768 to 32767)
 * @param deadzone Deadzone threshold (0-32767)
 * @return Adjusted value with deadzone applied
 */
int16_t hid_apply_deadzone(int16_t value, int16_t deadzone);

/**
 * Check if a button is pressed
 *
 * @param input Parsed Xbox input
 * @param button_mask Button mask (XBOX_BTN_*)
 * @return true if button is pressed
 */
static inline bool hid_button_pressed(const struct xbox_input *input, uint16_t button_mask)
{
    return (input->buttons & button_mask) != 0;
}

/* Default deadzone (about 10% of full range) */
#define HID_DEFAULT_DEADZONE 3277

/* Trigger threshold for "pressed" state */
#define HID_TRIGGER_THRESHOLD 100

#endif /* HID_PARSER_H */
