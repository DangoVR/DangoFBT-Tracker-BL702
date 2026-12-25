SDK_DEMO_PATH ?= $(abspath .)
BL_SDK_BASE ?= $(abspath ../../bouffalo_sdk)
export BL_SDK_BASE
LISTENER_RECEIVER ?= C00012345678
cmake_definition += -DLISTENER_RECEIVER=$(LISTENER_RECEIVER)
include $(BL_SDK_BASE)/project.build
