/*
 * SPDX-License-Identifier: Apache-2.0
 * Audio Module - PWM Tone Generation
 *
 * Timer-based PWM audio for feedback sounds on the micro:bit v2 speaker.
 */

#ifndef AUDIO_H
#define AUDIO_H

#include "robot_state.h"

/**
 * Initialize the audio module
 *
 * @return 0 on success, negative errno on failure
 */
int audio_init(void);
struct bt_conn;
bool audio_command(struct bt_conn *conn, const char *cmd);

/**
 * Start the audio thread
 * Processes sound events from sound_q
 */
void audio_start_thread(void);

/**
 * Play a sound event (non-blocking)
 * Sends event to audio thread via message queue
 *
 * @param event Sound event to play
 */
void audio_play(enum sound_event event);

/**
 * Stop any currently playing sound
 */
void audio_stop(void);

/**
 * Check if audio is currently playing
 *
 * @return true if a sound is playing
 */
bool audio_is_playing(void);

/**
 * Set muted state (for calibration mode)
 * When muted, only calibration sounds are played.
 *
 * @param muted true to mute regular sounds
 */
void audio_set_muted(bool muted);

/**
 * Check if audio is muted
 *
 * @return true if muted
 */
bool audio_is_muted(void);

#endif /* AUDIO_H */
