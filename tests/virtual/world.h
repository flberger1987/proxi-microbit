/* SPDX-License-Identifier: Apache-2.0 */
#pragma once
#include "zephyr_host.h"
enum { CLEAR, LEFT, RIGHT, CLOSED, WALL, REAR, DARK };
enum {
    NORMAL,
    JAM,
    ADC_LOSS,
    MAG_LOSS,
    MAG_DISTURBANCE,
    BRIGHT,
    CLOSE,
    FLASH_WRITE,
    FLASH_ERASE,
    FLASH_READ,
    CHECKPOINT_WRITE = 12,
    CORRUPT_PAGE_TAIL = 13
};
struct world {
    int scene, fault, walk, turn, speaker, range[2], contacts, turn_threshold;
    double turn_gain, coast, drive_tau;
    double x, y, heading, omega, speed, nearest;
    int posts, wall;
    double post[18][2];
    bool led, online, contact, fixed_bench;
    int echo_uv[2];
    unsigned page_erases, page_writes, journal_erases, journal_writes;
    uint32_t seed;
};
extern struct world sim;
extern uint8_t memory[512 * 1024];
void vp_place(int);
void vp_link(bool);
