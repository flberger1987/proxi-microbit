# SPDX-License-Identifier: Apache-2.0
# Project-local equivalent of upstream Zephyr PR 108980 (commit 1b93c8b).
# Only the affected NCS 3.4.2 source is copied. Leave the SDK checkout and
# controller assertions intact and use newer upstream versions as shipped.
function(proxi_nrf52_radio_timer)
  set(controller subsys__bluetooth__controller__ll_sw__nordic)
  if(NOT TARGET ${controller} OR NOT CONFIG_BT_LL_SW_SPLIT OR
     CONFIG_BT_CTLR_LLL_PREPARE_AT_MARGIN OR CONFIG_BT_CTLR_TIFS_HW OR
     CONFIG_BT_CTLR_SW_SWITCH_SINGLE_TIMER)
    return()
  endif()
  set(folder "${ZEPHYR_BASE}/subsys/bluetooth/controller/ll_sw/nordic/hal/nrf5/radio")
  set(source "${folder}/radio.c")
  if(NOT EXISTS "${source}")
    return()
  endif()
  file(SHA256 "${source}" digest)
  if(NOT digest STREQUAL "e978525437de0dc1a3da406adeccbcdf4fff0ace38823b53b6a5a2d756be84e7")
    message(STATUS "Different Nordic radio HAL. Using the SDK implementation as supplied.")
    return()
  endif()
  set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${source}")
  file(READ "${source}" original)
  string(REPLACE "hal_sw_switch_timer_start_ppi_config();"
                 "nrf_timer_task_trigger(SW_SWITCH_TIMER, NRF_TIMER_TASK_START); /* Zephyr #108980 */"
                 fixed "${original}")
  if(fixed STREQUAL original)
    message(FATAL_ERROR "Nordic SW switch timer site not found")
  endif()
  set(local "${CMAKE_CURRENT_BINARY_DIR}/proxi_radio.c")
  file(CONFIGURE OUTPUT "${local}" CONTENT "@fixed@" @ONLY)
  set_source_files_properties("${source}" TARGET_DIRECTORY ${controller} PROPERTIES HEADER_FILE_ONLY TRUE)
  target_include_directories(${controller} PRIVATE "${folder}")
  target_sources(${controller} PRIVATE "${local}")
  message(STATUS "Proxi: Nordic radio timer workaround for Zephyr #106450")
endfunction()
proxi_nrf52_radio_timer()
