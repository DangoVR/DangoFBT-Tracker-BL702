OUT ?= $(abspath build)
BL_SDK_BASE ?= $(abspath ../../bouffalo_sdk)
IOT ?= $(abspath $(BL_SDK_BASE)/../bl_iot_sdk/components)
CROSS ?= riscv64-unknown-elf-
CC := $(CROSS)gcc
LH := $(BL_SDK_BASE)/drivers/lhal
STD := $(BL_SDK_BASE)/drivers/soc/bl702/std/include
TC := $(BL_SDK_BASE)/components/wireless/bluetooth/blestack/src/common/tinycrypt
LM := $(IOT)/network/lmac154
ARCH := -march=rv32imfc_zicsr_zifencei -mabi=ilp32f
CPPFLAGS := -DARCH_RISCV -DBL702 -DZC_IN_RAM_WORKER -I../platform/include -I$(LM)/include -I$(TC)/include \
 -I$(LH)/include -I$(LH)/include/arch -I$(LH)/config/bl702 -I$(LH)/src/flash -I$(STD) -I$(STD)/hardware
CFLAGS := $(ARCH) -Os -Wall -ffreestanding -fno-builtin -fno-common -fshort-enums \
 -fno-jump-tables -fdata-sections -ffunction-sections -fstack-usage -MMD -MP
# One region per role, each provisioned once at 0x68000 (OTAW header byte 52 names the role).
COMMON := start.o rt.o update.o flash.o sha256.o utils.o
tracker_OBJS := $(addprefix $(OUT)/,$(COMMON) radio.o tracker.o)
tracker_LIBS := $(LM)/lib/liblmac154.a $(IOT)/platform/soc/bl702/bl702_rf/lib/libbl702_rf.a
receiver_OBJS := $(addprefix $(OUT)/,$(COMMON) receiver.o usb.o usbhw.o)
receiver_LIBS :=
REGIONS := $(OUT)/region_tracker.bin $(OUT)/region_receiver.bin
VPATH := $(TC)/source
.PHONY: all test
all: $(REGIONS) $(REGIONS:=.sha256) $(REGIONS:.bin=.uf2)
$(OUT):
	mkdir -p $@
$(OUT)/%.o: %.c | $(OUT)
	$(CC) $(CPPFLAGS) $(CFLAGS) -c $< -o $@
$(OUT)/start.o: start.S | $(OUT)
	$(CC) $(ARCH) -c $< -o $@
.SECONDEXPANSION:
$(OUT)/worker_%.elf: $$($$*_OBJS) $$($$*_LIBS) ram.ld
	$(CC) $(ARCH) -nostdlib -static -T ram.ld -Wl,--gc-sections,--emit-relocs,-Map,$(OUT)/worker_$*.map $($*_OBJS) $($*_LIBS) -lgcc -o $@
$(OUT)/worker_%.bin: $(OUT)/worker_%.elf check_link.py
	python3 check_link.py $(CROSS) $< $*
	$(CROSS)objcopy -O binary -j .text -j .data $< $@
$(OUT)/region_%.bin: $(OUT)/worker_%.bin pack.py
	python3 pack.py $(OUT) $*
$(OUT)/%.bin.sha256: $(OUT)/%.bin
	cd $(OUT) && shasum -a 256 $*.bin > $*.bin.sha256
$(OUT)/region_%.uf2: $(OUT)/region_%.bin ../../tools/uf2.py
	python3 ../../tools/uf2.py --region $<
test:
	python3 test_flash_model.py --tinycrypt $(TC)
.SECONDARY:
.DELETE_ON_ERROR:
-include $(sort $(tracker_OBJS:.o=.d) $(receiver_OBJS:.o=.d))
