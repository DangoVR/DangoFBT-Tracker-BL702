SDK_DEMO_PATH ?= $(abspath .)
BL_SDK_BASE ?= $(abspath ../../bouffalo_sdk)

export BL_SDK_BASE

ZC_BOARD ?= m0sense
cmake_definition += -DZC_BOARD=$(ZC_BOARD)
ifeq ($(ZC_BOARD),pcb2)
BUILD_DIR ?= build_pcb2
endif

include ../cfg/app.mk
include $(BL_SDK_BASE)/project.build
