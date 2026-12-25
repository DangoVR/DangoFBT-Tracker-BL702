# Use GNU Make (gmake on macOS). All targets are build-only.
export BL_SDK_BASE ?= $(CURDIR)/bouffalo_sdk
export PATH := $(CURDIR)/toolchain/riscv64-unknown-elf-gthread/bin:$(PATH)
BL702 = CHIP=bl702 BOARD=bl702dk

.PHONY: all setup tracker receiver m0sense boot-tracker boot-receiver regions test test-ota test-vqf
all: tracker receiver regions

setup:
	sh tools/setup-sdks.sh

boot-tracker:
	$(MAKE) -C firmware/boot2 $(BL702) BOOT2_BOARD=bl702s

boot-receiver:
	$(MAKE) -C firmware/boot2 $(BL702) BOOT2_BOARD=pcb2

tracker: boot-tracker
	$(MAKE) -C firmware/tracker $(BL702) ZC_BOARD=bl702s

receiver: boot-receiver
	$(MAKE) -C firmware/receiver $(BL702) ZC_BOARD=pcb2

regions:
	$(MAKE) -C firmware/ram_update OUT=$(CURDIR)/firmware/ram_update/build_pcb2

m0sense:
	$(MAKE) -C firmware/boot2 $(BL702)
	$(MAKE) -C firmware/tracker $(BL702) ZC_BOARD=m0sense
	$(MAKE) -C firmware/receiver $(BL702) ZC_BOARD=m0sense

test:
	sh tools/test.sh

VQF_REFERENCE ?= --baseline
test-vqf:
	python3 firmware/tests/vqf_replay.py $(VQF_REFERENCE)

test-ota: all
	python3 firmware/tests/ota_tool_test.py firmware/tracker/build_bl702s_release/build_out/dangofbt_tracker_bl702.bin
	python3 firmware/tests/receiver_ota_test.py firmware/receiver/build_pcb2/build_out/dangofbt_receiver_bl702.bin firmware/ram_update/build_pcb2

# Independent RP2350 project. Keep the BL702 defaults unchanged.
.PHONY: setup-dock dock test-dock
setup-dock:
	sh firmware/dock/setup.sh

dock:
	cmake -S firmware/dock -B firmware/dock/build -G Ninja -DPICO_NO_FLASH=0
	cmake --build firmware/dock/build

test-dock:
	sh firmware/dock/tests/run.sh
