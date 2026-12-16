#!/usr/bin/env bash
# SPDX-License-Identifier: Apache-2.0
set -euo pipefail
cd "$(dirname "$0")/.."
tmp="$(mktemp -d)"
trap 'rm -rf "$tmp"' EXIT
src=imu_orientation/firmware/src
cc -std=c11 -Wall -Wextra -Werror -fsanitize=address,undefined -I "$src" \
   tests/test_core.c "$src"/{hid_parser,heading_filter,mahony_filter,ir_range}.c \
   -lm -o "$tmp/test_core"
"$tmp/test_core"

# test_ble.c provides the fake API. Keep placeholders out of target includes.
for h in kernel bluetooth/{bluetooth,conn,gatt,hci} settings/settings; do
    mkdir -p "$tmp/zephyr/$(dirname "$h")"
    touch "$tmp/zephyr/$h.h"
done
cc -std=c11 -Wall -Wextra -Werror -fsanitize=address,undefined -I "$src" -I "$tmp" \
   tests/test_ble.c "$src/hid_parser.c" "$src/keyboard_hid.c" -o "$tmp/test_ble"
"$tmp/test_ble"

# The host adapter replaces radio, clock and NVS, leaving the firmware math intact.
mkdir -p "$tmp/zephyr/bluetooth/services" "$tmp/zephyr/sys"
touch "$tmp/zephyr/bluetooth/services/nus.h" "$tmp/zephyr/sys/crc.h"
cc -std=c11 -Wall -Wextra -Werror -fsanitize=address,undefined -I "$src" -I "$tmp" \
   tests/test_mag_service.c "$src"/{mag_model,heading_filter,mahony_filter}.c -lm -o "$tmp/test_mag"
"$tmp/test_mag"

cc -std=c11 -Wall -Wextra -Werror -fsanitize=address,undefined -I "$src" -I "$tmp" \
   tests/test_fft_service.c "$src"/{mag_fft,sound_bank}.c -lm -o "$tmp/test_fft"
"$tmp/test_fft"

cc -std=c11 -Wall -Wextra -Werror -fsanitize=address,undefined -I "$src" \
   tests/test_navigation.c "$src/nav_core.c" -lm -o "$tmp/test_navigation"
"$tmp/test_navigation"

printf '#define printk(...) ((void)0)\n' >"$tmp/zephyr/sys/printk.h"
cc -std=c11 -Wall -Wextra -Werror -fsanitize=address,undefined -I "$src" -I "$tmp" \
   tests/test_nav_loop.c "$src"/{nav_core,heading_filter,mahony_filter,yaw_controller}.c \
   -lm -o "$tmp/test_nav_loop"
"$tmp/test_nav_loop"

cc -std=c11 -O1 -Wall -Wextra -Werror -fsanitize=address,undefined -fno-sanitize-recover=all -I "$src" \
    tests/test_terrain.c "$src/nav_core.c" -lm -o "$tmp/test_terrain"
"$tmp/test_terrain"

cc -std=c11 -Wall -Wextra -Werror -fsanitize=address,undefined -fno-sanitize-recover=all -I "$src" \
    tests/test_attitude.c "$src"/{orientation,mahony_filter,heading_filter}.c -lm -o "$tmp/test_attitude"
"$tmp/test_attitude"
