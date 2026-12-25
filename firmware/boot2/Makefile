SDK_DEMO_PATH ?= $(abspath .)
BL_SDK_BASE ?= $(abspath ../../bouffalo_sdk)

export BL_SDK_BASE

CONFIG_COREDUMP := n
CONFIG_BOOT2_VER ?= 1.0.0
CONFIG_BOOT2_ANTI_ROLLBACK_VER ?= 0

cmake_definition+=-DCONFIG_BOOT2_VER=${CONFIG_BOOT2_VER}
cmake_definition+=-DCONFIG_BOOT2_ANTI_ROLLBACK_VER=$(CONFIG_BOOT2_ANTI_ROLLBACK_VER)

# Board variants. Default (no BOOT2_BOARD) = M0sense only: no LEDs, SW0 on
# GPIO2 held at reset opens the UF2 drive. BOOT2_BOARD=bl702s = BL702S tracker board: no button
# (GPIO2 is CHG_N), mis-bound RGB LED (hardware/pcb/tracker/WIRING.md section 6, measured): GPIO1 is the
# common anode (high = powered), GPIO0 the blue cathode (UF2 drive open), GPIO14 the green cathode (no
# valid app / refused file). UART0 is not muxed onto GPIO14/15 (BOOT2_NO_UART): no UART is wired.
ifeq ($(BOOT2_BOARD),bl702s)
BOOT2_IAP_BUTTON_PIN ?= -1
BOOT2_LED_ANODE_PIN ?= 1
BOOT2_LED_UF2_PIN ?= 0
BOOT2_LED_NOAPP_PIN ?= 14
BOOT2_NO_UART ?= 1
BUILD_DIR ?= build_bl702s
BOOT2_REG_PEEK ?= 1
cmake_definition+=-DBOOT2_UF2_BL702S=1
endif
ifeq ($(BOOT2_BOARD),pcb2)
# Receiver SW0 is BOOT, not TCK. GPIO14 is the red LED, GPIO15 is PA enable.
BUILD_DIR ?= build_pcb2
cmake_definition+=-DBOOT2_UF2_PCB2=1 -DBOOT2_NO_UART=1 -DBOOT2_IAP_BUTTON_PIN=-1
endif
ifeq ($(BOOT2_NO_UART),1)
cmake_definition+=-DBOOT2_NO_UART=1
endif
ifdef BOOT2_LED_ANODE_PIN
cmake_definition+=-DBOOT2_LED_ANODE_PIN=$(BOOT2_LED_ANODE_PIN)
endif
ifeq ($(BOOT2_REG_PEEK),1)
cmake_definition+=-DBOOT2_REG_PEEK=1
endif
ifdef BOOT2_IAP_BUTTON_PIN
cmake_definition+=-DBOOT2_IAP_BUTTON_PIN=$(BOOT2_IAP_BUTTON_PIN)
endif
ifdef BOOT2_LED_NOAPP_PIN
cmake_definition+=-DBOOT2_LED_NOAPP_PIN=$(BOOT2_LED_NOAPP_PIN)
endif
ifdef BOOT2_LED_UF2_PIN
cmake_definition+=-DBOOT2_LED_UF2_PIN=$(BOOT2_LED_UF2_PIN)
endif

include $(BL_SDK_BASE)/project.build
