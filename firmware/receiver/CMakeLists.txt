cmake_minimum_required(VERSION 3.15)

find_package(bouffalo_sdk REQUIRED HINTS $ENV{BL_SDK_BASE})

get_filename_component(PORT "${CMAKE_CURRENT_LIST_DIR}/.." ABSOLUTE)
get_filename_component(IOT "$ENV{BL_SDK_BASE}/../bl_iot_sdk/components" ABSOLUTE)
set(ROLE receiver)

sdk_add_include_directories(${PORT}/platform/config)
sdk_add_include_directories(${IOT}/network/lmac154/include)
sdk_add_link_libraries(${IOT}/network/lmac154/lib/liblmac154.a ${IOT}/platform/soc/bl702/bl702_rf/lib/libbl702_rf.a)
sdk_add_link_options(-Wl,--wrap=interrupt_entry)
include(${PORT}/cfg/app.cmake)
if(ZC_BOARD STREQUAL "pcb2")
  # Keep the SDK console off GPIO14/15, even during board_init().
  sdk_add_link_options(-Wl,--wrap=bflb_gpio_uart_init)
elseif(ZC_BOARD AND NOT ZC_BOARD STREQUAL "m0sense")
  message(FATAL_ERROR "Unknown receiver ZC_BOARD=${ZC_BOARD}")
endif()
sdk_set_main_file(${PORT}/platform/src/bl_main.c)

# Keep the SDK board layout; insert one output section in the build copy.
set(board_ld ${BL_SDK_BASE}/bsp/board/${BOARD}/bl702_flash.ld)
file(READ ${board_ld} layout)
string(REPLACE ".noinit_data (NOLOAD)" "INCLUDE zc_watchdog.ld\n    .noinit_data (NOLOAD)" layout "${layout}")
file(WRITE ${CMAKE_BINARY_DIR}/receiver.ld "${layout}")
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS ${board_ld})
sdk_add_link_options(-L${PORT}/platform)
sdk_set_linker_script(${CMAKE_BINARY_DIR}/receiver.ld)
project(dangofbt_${ROLE})
set_property(TARGET ${proj_name}.elf APPEND PROPERTY LINK_DEPENDS ${PORT}/platform/zc_watchdog.ld)
# Same slot as the tracker: 0x10000..0x67FFF, below the RAM engine region at 0x68000.
add_custom_command(TARGET combine POST_BUILD COMMAND python3 ${PORT}/tests/check_app.py
  "${BIN_FILE}" "${ROLE}" "${ZC_BOARD}" "${CMAKE_OBJDUMP}" VERBATIM)
# Canonical boot header (body SHA-256, required by the RAM engine) in place, plus the .uf2 for esb_ota.py and boot2's UF2 drive.
add_custom_command(TARGET combine POST_BUILD COMMAND python3 ${PORT}/../tools/uf2.py "${BIN_FILE}" VERBATIM)

# Fork + compat sources: compiled without the SDK's force-included autoconfig.h (its CONFIG_* and
# IS_ENABLED clash with Zephyr's), with the fork's own generated config instead.
file(GLOB_RECURSE FORK_SRCS ${PORT}/fork/${ROLE}/src/*.c)
list(FILTER FORK_SRCS EXCLUDE REGEX ".*/(data_collect|data_collect_hid|receiver_ota)\\.c$")
list(FILTER FORK_SRCS EXCLUDE REGEX ".*/connection/rssi_scan.*\\.c$")
file(GLOB ZC_SRCS ${PORT}/zcompat/src/*.c ${PORT}/zcompat/src/nvs/*.c)
set(PLATFORM_SRCS
    ${PORT}/platform/src/zc_devices.c
    ${PORT}/platform/src/zc_usb.c
    ${PORT}/platform/src/receiver_serial.c
    ${PORT}/platform/src/rf_shim.c
    ${PORT}/platform/src/${ROLE}_stubs.c
    ${PORT}/esb/esb_bl702.c)
# Receiver self-OTA: region check shared with the tracker, handoff into the RAM engine at 0x68000.
set(TC ${BL_SDK_BASE}/components/wireless/bluetooth/blestack/src/common/tinycrypt)
list(APPEND PLATFORM_SRCS ${PORT}/fork/tracker/src/system/esb_ota_flash.c ${TC}/source/sha256.c ${TC}/source/utils.c)
target_sources(app PRIVATE ${PORT}/platform/src/zc_enter_ram.S)

add_library(fork OBJECT ${FORK_SRCS} ${ZC_SRCS} ${PLATFORM_SRCS} ${PORT}/platform/src/zc_main.c)
if(ZC_BOARD STREQUAL "pcb2")
  target_compile_definitions(fork PRIVATE ZC_BOARD_PCB2=1)
  target_include_directories(fork PRIVATE ${PORT}/boards/pcb2)
  target_sources(fork PRIVATE ${PORT}/platform/src/pcb2_fem.c)
endif()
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
target_include_directories(fork PRIVATE
    ${TC}/include ${BL_SDK_BASE}/drivers/lhal/src/flash
    ${PORT}/zcompat/include ${PORT}/fork/${ROLE}/src
    ${PORT}/platform/include ${PORT}/platform/include/${ROLE} ${SDK_INC})
target_compile_definitions(fork PRIVATE ${SDK_DEF} ZC_ROLE_RECEIVER=1 OTA_RAM=1 OTA_REGION_ROLE=1 CONFIG_NVS_LOG_LEVEL=2
    ${DANGOFBT_BUILD_INFO})
target_compile_options(fork PRIVATE ${FORK_OPT}
    "SHELL:-include ${PORT}/cfg/autoconf_${ROLE}.h" "SHELL:-include ${PORT}/cfg/autoconf_extra_${ROLE}.h"
    -Os -flto=auto -Wno-unused-function -Wno-unused-variable -Wno-unused-but-set-variable)
if(NOT DEFINED ENV{ZC_FLASH_32M}) # XIP flash at 72 MHz instead of the boot header's 32 MHz XCLK (zc_main.c)
  target_compile_definitions(fork PRIVATE ZC_FLASH_72M)
endif()
if(DEFINED ENV{ZC_TDMA_FULL_HOUSE_TEST}) # validation: lay out 16 slots however few trackers are active
  target_compile_definitions(fork PRIVATE ZC_TDMA_FULL_HOUSE_TEST)
endif()
if(ZC_PATH_DIAG OR "$ENV{ZC_PATH_DIAG}" STREQUAL "1")
  target_compile_definitions(fork PRIVATE ZC_PATH_DIAG=1)
endif()
if("$ENV{ZC_TDMA_DIAG}" STREQUAL "1") # debug: upstream per-tracker arrival-phase histograms ("health" console command), ~24 KB RAM
  target_compile_definitions(fork PRIVATE CONFIG_TDMA_DIAGNOSTICS=1)
endif()
set_source_files_properties(${PORT}/fork/${ROLE}/src/main.c PROPERTIES COMPILE_DEFINITIONS main=zc_app_main)
target_sources(app PRIVATE $<TARGET_OBJECTS:fork>)
