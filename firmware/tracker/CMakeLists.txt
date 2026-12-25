cmake_minimum_required(VERSION 3.15)

find_package(bouffalo_sdk REQUIRED HINTS $ENV{BL_SDK_BASE})

get_filename_component(PORT "${CMAKE_CURRENT_LIST_DIR}/.." ABSOLUTE)
get_filename_component(SHARED_ROOT "${BL_SDK_BASE}/.." ABSOLUTE)
set(IOT ${SHARED_ROOT}/bl_iot_sdk/components)
set(ROLE tracker)

sdk_add_include_directories(${PORT}/platform/config)
sdk_add_include_directories(${IOT}/network/lmac154/include)
sdk_add_link_libraries(${IOT}/network/lmac154/lib/liblmac154.a ${IOT}/platform/soc/bl702/bl702_rf/lib/libbl702_rf.a)
sdk_add_link_options(-Wl,--wrap=interrupt_entry)
include(${PORT}/cfg/app.cmake)
option(OTA_RAM "Enable handoff to the locally installed RAM updater" ON)
option(ZC_PATH_DIAG "Enable pose path timing diagnostics" OFF)
set(IDLE_WFI_DEFAULT OFF)
if(ZC_BOARD STREQUAL "bl702s")
  set(IDLE_WFI_DEFAULT ON)
endif()
option(ZC_IDLE_WFI "Use shallow CPU sleep in the BL702S idle task" ${IDLE_WFI_DEFAULT})
if(ZC_IDLE_WFI)
  if(NOT ZC_BOARD STREQUAL "bl702s")
    message(FATAL_ERROR "ZC_IDLE_WFI requires the BL702S tracker")
  endif()
  sdk_add_compile_definitions(-DZC_IDLE_WFI=1)
endif()
sdk_set_main_file(${PORT}/platform/src/bl_main.c)

sdk_add_link_options(-L${PORT}/platform)
if(ZC_BOARD STREQUAL "bl702s")
  sdk_set_linker_script(${PORT}/platform/bl702s_xip_math.ld)
else()
  sdk_set_linker_script(${PORT}/platform/bl702_flash_tcm.ld)
endif()

project(dangofbt_${ROLE})
set_property(TARGET ${proj_name}.elf APPEND PROPERTY LINK_DEPENDS
    ${PORT}/platform/zc_watchdog.ld ${PORT}/platform/bl702_flash_tcm.ld)
# Check the deployable file (including its boot header and final padding).
add_custom_command(TARGET combine POST_BUILD COMMAND python3 ${PORT}/tests/check_app.py
  "${BIN_FILE}" "${ROLE}" "${ZC_BOARD}" "${CMAKE_OBJDUMP}" VERBATIM)
# Canonical boot header (body SHA-256) in place, plus the .uf2 for esb_ota.py.
add_custom_command(TARGET combine POST_BUILD COMMAND python3 ${PORT}/../tools/uf2.py "${BIN_FILE}" VERBATIM)

# Fork + compat sources: compiled without the SDK's force-included autoconfig.h (its CONFIG_* and
# IS_ENABLED clash with Zephyr's), with the fork's own generated config instead.
file(GLOB_RECURSE FORK_SRCS ${PORT}/fork/${ROLE}/src/*.c)
# same filters as the fork's CMakeLists for our config (no HID transport, TDMA diagnostics)
list(FILTER FORK_SRCS EXCLUDE REGEX ".*/(hid|radio_capture)\\.c$")
if(NOT ZC_DIAGNOSTICS)
  list(FILTER FORK_SRCS EXCLUDE REGEX ".*/sensor/diagnostics\\.c$")
endif()
# Calibration prompts are user interaction, even in quiet builds.
file(GLOB prompts ${PORT}/fork/tracker/src/sensor/calibration/cal_*.c ${PORT}/fork/tracker/src/sensor/calibration/calibration.c)
set_source_files_properties(${prompts} PROPERTIES COMPILE_DEFINITIONS ZCOMPAT_LOG_MAX_LEVEL=3)
# The port uses VQF and has no temperature-calibration or heater backend.
list(FILTER FORK_SRCS EXCLUDE REGEX ".*/(eqf|tcal_runtime|tcal_mls_lut|tcal_heated|heater)\\.c$")
# raw IMU collection is off (its source only builds with it on)
list(FILTER FORK_SRCS EXCLUDE REGEX ".*/sensor/raw_collection\\.c$")
# nRF hardware drivers replaced by BL702 backends behind the fork's headers
list(FILTER FORK_SRCS EXCLUDE REGEX ".*/system/(battery|clock_control)\\.c$")
# Both boards use the fork's sensor table and drivers.
list(FILTER FORK_SRCS EXCLUDE REGEX ".*/sensor/mag/.*\\.c$")
if(ZC_BOARD STREQUAL "bl702s")
  set(BOARD_SRCS ${PORT}/platform/src/zc_spi.c ${PORT}/platform/src/zc_button_off.c)
  list(FILTER FORK_SRCS EXCLUDE REGEX ".*/sensor/imu/(ICM.*|LSM6DSM|LSM6DSO|QMI8658)\\.c$")
  list(APPEND FORK_SRCS ${PORT}/fork/tracker/src/sensor/mag/MMC5603NJ.c)
  if(NOT DEFINED ZC_BL702S_LED_MIRRORED)
    set(ZC_BL702S_LED_MIRRORED 1)
  endif()
  if(NOT ZC_BL702S_LED_MIRRORED MATCHES "^[01]$")
    message(FATAL_ERROR "ZC_BL702S_LED_MIRRORED must be 0 or 1")
  endif()
  set(BOARD_DEFS ZC_BOARD_BL702S LSM6DSV_SHUB_EXTERNAL_PULLUPS=1 ZC_BL702S_LED_MIRRORED=${ZC_BL702S_LED_MIRRORED} CONFIG_SENSOR_DRV_LSM6DSV=1 CONFIG_SENSOR_USE_MAGNETOMETER=1
      CONFIG_SENSOR_DRV_MMC5603NJ=1)
elseif(NOT ZC_BOARD OR ZC_BOARD STREQUAL "m0sense")
  list(FILTER FORK_SRCS EXCLUDE REGEX ".*/sensor/calibration/(online_mag|mag_fit)\\.c$")
  set_source_files_properties(${PORT}/fork/${ROLE}/src/sensor/fusion/vqf/vqf.c
      PROPERTIES COMPILE_OPTIONS "-O2;-fno-lto")
  list(FILTER FORK_SRCS EXCLUDE REGEX ".*/sensor/imu/(ICM|LSM).*\\.c$")
else()
  message(FATAL_ERROR "Unknown ZC_BOARD: ${ZC_BOARD}")
endif()
list(APPEND FORK_SRCS ${PORT}/fork/${ROLE}/vqf-c/src/vqf.c)
file(GLOB ZC_SRCS ${PORT}/zcompat/src/*.c ${PORT}/zcompat/src/nvs/*.c)
set(PLATFORM_SRCS ${BOARD_SRCS}
    ${PORT}/platform/src/zc_devices.c
    ${PORT}/platform/src/zc_usb.c
    ${PORT}/platform/src/zc_i2c.c
    ${PORT}/platform/src/rf_shim.c
    ${PORT}/platform/src/${ROLE}_stubs.c
    ${PORT}/platform/src/battery_bl702.c
    ${PORT}/platform/src/clock_control_bl702.c
    ${PORT}/esb/esb_bl702.c)

if(OTA_RAM)
  set(TC ${BL_SDK_BASE}/components/wireless/bluetooth/blestack/src/common/tinycrypt)
  set(OTA_INCLUDES ${TC}/include ${BL_SDK_BASE}/drivers/lhal/src/flash)
  list(APPEND PLATFORM_SRCS ${TC}/source/sha256.c ${TC}/source/utils.c)
  target_sources(app PRIVATE ${PORT}/platform/src/zc_enter_ram.S)
endif()

add_library(fork OBJECT ${FORK_SRCS} ${ZC_SRCS} ${PLATFORM_SRCS} ${PORT}/platform/src/zc_main.c)
get_target_property(SDK_INC sdk_intf_lib INTERFACE_INCLUDE_DIRECTORIES)
get_target_property(SDK_DEF sdk_intf_lib INTERFACE_COMPILE_DEFINITIONS)
get_target_property(SDK_OPT sdk_intf_lib INTERFACE_COMPILE_OPTIONS)
set(FORK_OPT "")
set(skip_next FALSE)
foreach(o ${SDK_OPT})
  if(skip_next)
    set(skip_next FALSE)
  elseif(o STREQUAL "-include")
    set(skip_next TRUE)
  else()
    list(APPEND FORK_OPT ${o})
  endif()
endforeach()

# VQF build switches the fork's CMakeLists derives from Kconfig
file(STRINGS ${PORT}/cfg/autoconf_${ROLE}.h AUTOCONF REGEX "^#define CONFIG_SENSOR_VQF_")
# BL702 has a single-precision FPU only: keep doubles to the Butterworth filter state (vqf-c's own switch)
# vqf.h selects mixed precision for both the firmware and the host replay.
set(VQF_DEFS VQF_EXACT_LP VQF_EXACT_MEAN VQF_EXACT_INV)
set_source_files_properties(${PORT}/fork/${ROLE}/vqf-c/src/vqf.c
    PROPERTIES COMPILE_OPTIONS "-fbuiltin;-fno-lto;-fno-fast-math;-ffp-contract=off")
if(ZC_VQF_BENCH)
  list(APPEND VQF_DEFS CONFIG_VQF_BENCH=1)
endif()
foreach(pair ADAPTIVE_BIAS REST_TRANSITION FAST_REST_RECOVERY CYCLE_BIAS_OBSERVATION)
  if(AUTOCONF MATCHES "CONFIG_SENSOR_VQF_${pair} 1")
    list(APPEND VQF_DEFS VQF_${pair})
  endif()
endforeach()
if(AUTOCONF MATCHES "CONFIG_SENSOR_VQF_OUTPUT_OBSERVER 1")
  list(APPEND VQF_DEFS VQF_OUTPUT_OBSERVER VQF_OUTPUT_TAU_ACC=3.264f)
endif()

target_include_directories(fork PRIVATE
    ${OTA_INCLUDES}
    ${PORT}/zcompat/include ${PORT}/fork/${ROLE}/src ${PORT}/fork/${ROLE}/vqf-c/src
    ${PORT}/platform/include ${PORT}/platform/include/${ROLE} ${SDK_INC})
if("$ENV{ZC_BOOT_GUARD}" STREQUAL "1")
  list(APPEND VQF_DEFS ZC_BOOT_GUARD) # opt-in bring-up aid: unenumerated/wedged app -> watchdog -> boot2 USB IAP (zc_main.c)
endif()
if(NOT DEFINED ENV{ZC_FLASH_32M})
  list(APPEND VQF_DEFS ZC_FLASH_72M) # XIP flash at 72 MHz instead of the boot header's 32 MHz XCLK
endif()
if(DEFINED ENV{ZC_BOOT_GUARD_SELFTEST} AND NOT "$ENV{ZC_BOOT_GUARD}" STREQUAL "1")
  message(FATAL_ERROR "Boot guard self-test requires ZC_BOOT_GUARD=1")
endif()
if(DEFINED ENV{ZC_BOOT_GUARD_SELFTEST})
  list(APPEND VQF_DEFS ZC_BOOT_GUARD_SELFTEST=$ENV{ZC_BOOT_GUARD_SELFTEST})
endif()
if(DEFINED ENV{ZC_JTAG_SAFE})
  list(APPEND VQF_DEFS ZC_JTAG_SAFE) # board 4: keep GPIO2 (TCK) for JTAG
endif()
target_compile_definitions(fork PRIVATE ZC_ROLE_TRACKER=1 OTA_RAM=$<BOOL:${OTA_RAM}> ZC_PATH_DIAG=$<BOOL:${ZC_PATH_DIAG}> ${SDK_DEF} ${VQF_DEFS} ${BOARD_DEFS} CONFIG_NVS_LOG_LEVEL=2
    ${DANGOFBT_BUILD_INFO})
target_compile_options(fork PRIVATE ${FORK_OPT}
    "SHELL:-include ${PORT}/cfg/autoconf_${ROLE}.h" "SHELL:-include ${PORT}/cfg/autoconf_extra_${ROLE}.h"
    -Os -flto=auto -Wno-unused-function -Wno-unused-variable -Wno-unused-but-set-variable)
set_source_files_properties(${PORT}/fork/${ROLE}/src/main.c PROPERTIES COMPILE_DEFINITIONS main=zc_app_main)
target_sources(app PRIVATE $<TARGET_OBJECTS:fork>)
