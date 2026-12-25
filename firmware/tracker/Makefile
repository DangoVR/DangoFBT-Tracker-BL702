SDK_DEMO_PATH ?= $(abspath .)
BL_SDK_BASE ?= $(abspath ../../bouffalo_sdk)

export BL_SDK_BASE

OTA_RAM ?= 1
ZC_PATH_DIAG ?= 0
ZC_IDLE_WFI ?= $(if $(filter bl702s,$(ZC_BOARD)),1,0)
cmake_definition += -DZC_IDLE_WFI=$(ZC_IDLE_WFI)
cmake_definition += -DOTA_RAM=$(OTA_RAM) -DZC_PATH_DIAG=$(ZC_PATH_DIAG)

ZC_BOARD ?= m0sense
ZC_VQF_BENCH ?= 0
cmake_definition += -DZC_VQF_BENCH=$(ZC_VQF_BENCH)
ifeq ($(ZC_VQF_BENCH),1)
override ZC_DIAGNOSTICS := 1
BUILD_DIR ?= build_$(ZC_BOARD)_bench
endif
cmake_definition += -DZC_BOARD=$(ZC_BOARD)
ifeq ($(ZC_BOARD),bl702s)
ifeq ($(ZC_BOOT_GUARD),1)
BUILD_DIR ?= build_bl702s_guard$(ZC_BOOT_GUARD_SELFTEST)
else
BUILD_DIR ?= build_bl702s_release
endif
ZC_BL702S_LED_MIRRORED ?= 1
cmake_definition += -DZC_BL702S_LED_MIRRORED=$(ZC_BL702S_LED_MIRRORED)
endif

include ../cfg/app.mk
include $(BL_SDK_BASE)/project.build
