/*
 * SPDX-License-Identifier: Apache-2.0
 * Firmware version definition
 */

#ifndef VERSION_H
#define VERSION_H

#include <stdint.h>

/* Build number supplied by build_ncs.sh through CMake */
#ifndef BUILD_NUMBER
#define BUILD_NUMBER 0
#endif

/* Stringify macros */
#define _STR_HELPER(x) #x
#define _STR(x) _STR_HELPER(x)

/* Firmware version string */
#define FW_VERSION_MAJOR 1
#define FW_VERSION_MINOR 0
#define FW_VERSION_PATCH 0
#define FW_VERSION_SUFFIX "ble"

#define FW_VERSION_PREFIX _STR(FW_VERSION_MAJOR) "." _STR(FW_VERSION_MINOR) "." \
                          _STR(FW_VERSION_PATCH) "-" FW_VERSION_SUFFIX "."
#define FW_VERSION_TEXT FW_VERSION_PREFIX _STR(BUILD_NUMBER)

/* Embedded version marker for OTA tool detection.
 * Uses a unique prefix "FWVER=" that won't appear elsewhere in the binary. */
#define FW_VERSION_MARKER "FWVER=" FW_VERSION_TEXT

/* One fixed-size record shared by the boot log, NUS and reset tracking. */
struct proxi_release_info {
    uint32_t trace_magic;
    char marker[28];
};
_Static_assert(sizeof(FW_VERSION_MARKER) <= 28, "Firmware marker is too long");
extern const struct proxi_release_info proxi_release;
#define FW_VERSION (proxi_release.marker + sizeof("FWVER=") - 1)

/* Use the release record for the short, non-blocking startup display too. */
#define FW_BUILD_LABEL (FW_VERSION + sizeof(FW_VERSION_PREFIX) - 1)
#define FW_BUILD_DIGITS (sizeof(_STR(BUILD_NUMBER)) - 1)

#endif /* VERSION_H */
