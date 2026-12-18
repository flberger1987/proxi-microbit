# SPDX-License-Identifier: Apache-2.0

cmake_minimum_required(VERSION 3.20.0)
option(PROXI_STABLE_LAYOUT "Use the slot-relative nRF52833 flash layout" OFF)
if(PROXI_STABLE_LAYOUT)
    include(cmake/layout.cmake)
endif()
find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})

project(imu_orientation)
if(PROXI_STABLE_LAYOUT)
    zephyr_linker_sources(ROM_START SORT_KEY 0x9proxi linker/assets.ld)
endif()

# build_ncs.sh passes the same build number to both linked images.
if(DEFINED BUILD_NUMBER)
    target_compile_definitions(app PRIVATE BUILD_NUMBER=${BUILD_NUMBER})
    message(STATUS "Build number: ${BUILD_NUMBER}")
endif()

target_sources(app PRIVATE
    # Core
    src/main.c
    src/robot_state.c
    src/reset_trace.c

    # IMU/Sensors
    src/sensors.c
    src/heading_filter.c
    src/mag_model.c
    src/mag_service.c
    src/mag_fft.c
    src/fft_service.c
    src/sound_bank.c
    src/orientation.c
    src/mahony_filter.c

    # Communication
    src/serial_output.c
    src/smp_bt.c
    src/ble_output.c
    src/telemetry.c

    # Xbox Controller
    src/ble_central.c
    src/ble_keyboard.c
    src/keyboard_hid.c
    src/hid_parser.c

    # Actuators
    src/motor_driver.c
    src/audio.c
    src/bench.c
    src/dance.c

    # Control
    src/yaw_controller.c

    # Sensors (additional)
    src/ir_sensors.c
    src/ir_range.c
    src/ir_profile.c

    # Autonomous Navigation
    src/autonomous_nav.c
    src/nav_core.c

    # OTA/Bootloader
    src/boot_control.c
    src/ota_update.c

    # Testing
    src/sysid.c
)

option(PROXI_MOTOR_TEST "Enable direct GPIO tests over serial on the bench" OFF)
if(PROXI_MOTOR_TEST)
    target_sources(app PRIVATE src/motor_test.c)
    target_compile_definitions(app PRIVATE PROXI_MOTOR_TEST)
endif()

option(PROXI_IR_PROBE "Enable the P12 hardware probe on boot with A held" OFF)
if(PROXI_IR_PROBE)
    target_sources(app PRIVATE src/ir_probe.c)
    target_compile_definitions(app PRIVATE PROXI_IR_PROBE)
endif()

include(cmake/radio_timer.cmake)
