#!/usr/bin/env bash
# SPDX-License-Identifier: Apache-2.0
set -euo pipefail
cd "$(dirname "$0")/../.."
d="$(mktemp -d)"
trap 'rm -rf "$d"' EXIT
v=tests/virtual
s=imu_orientation/firmware/src
for h in kernel device sys/{printk,time_units,crc,reboot} input/input display/mb_display \
    bluetooth/{bluetooth,conn,gatt,hci,services/nus} drivers/{adc,gpio,pwm,sensor,i2c,flash} \
    settings/settings storage/flash_map; do
    mkdir -p "$d/zephyr/$(dirname "$h")"
    touch "$d/zephyr/$h.h"
done
flags=(-std=gnu11 -O1 -g -Wall -Wextra -Werror -Wno-unused-parameter -Wno-unused-const-variable
       -Wno-sign-compare -Wno-format -Wno-address-of-packed-member -DCONFIG_SOC_FLASH_NRF_RADIO_SYNC_TICKER=1 -DBUILD_NUMBER=57)
if [[ "${2:-}" == sanitize ]];then flags+=(-fsanitize=address,undefined -fno-sanitize-recover=all);fi
cc "${flags[@]}" -I"$s" -I"$v" -I"$d" -include "$v/zephyr_host.h" \
   "$v"/{scheduler,entry,controller,hardware,runner}.c \
   "$s"/{robot_state,reset_trace,sensors,heading_filter,mag_model,mag_service,mag_fft,fft_service,sound_bank,orientation,mahony_filter,serial_output,smp_bt,ble_output,keyboard_hid,telemetry,hid_parser,motor_driver,audio,bench,dance,yaw_controller,ir_sensors,ir_range,ir_profile,autonomous_nav,nav_core,boot_control,ota_update,sysid}.c \
   -pthread -lm -o "$1"
