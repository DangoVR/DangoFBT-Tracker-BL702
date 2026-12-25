/*
	SlimeVR Code is placed under the MIT license
	Copyright (c) 2025 SlimeVR Contributors
*/
/* BL702 receiver self-OTA: esb_ota.py --receiver-info / --receiver-update (id 0xFE).
 * The app answers QUERY_INFO and checks BEGIN. Nothing is staged: on an accepted
 * BEGIN it stops the radio and hands the enumerated USB device to the receiver RAM
 * engine provisioned at 0x68000 (firmware/ram_update receiver.c). The engine answers
 * READY and takes the image over the same HID endpoints, rewriting 0x10000..0x67FFF
 * in place. A refused BEGIN gets its STATUS here and the app keeps running. */
#include "receiver_ota.h"
#include "hid.h"
#include "build_defines.h"
#include "connection/esb.h"
#include <esb.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/byteorder.h>
#include <errno.h>
#include <string.h>

#include "zc_watchdog.h"
/* Region check and FW_INFO layout, shared with the tracker. */
#include "../../tracker/src/system/esb_ota_flash.h"

enum { QUERY_INFO = 0xf0, FW_INFO, BEGIN, DATA, STATUS };
static volatile bool handing_off;

int zc_usb_ota_handoff(struct zc_ram_usb *usb); /* firmware/platform/src/zc_usb.c */

bool receiver_ota_is_active(void)
{
	return handing_off;
}

static void fw_info(void)
{
	uint8_t info[2 + 6 * 13], r[16] = {FW_INFO, RECEIVER_OTA_ID};
	ota_fw_info(info, RECEIVER_OTA_ID, FW_VERSION_MAJOR, FW_VERSION_MINOR, FW_VERSION_PATCH, BUILD_YEAR, BUILD_MONTH,
		    BUILD_DAY, BUILD_HOUR, BUILD_MIN, BUILD_SEC, ota_image_size(), CONFIG_BOARD_TARGET);
	for (unsigned i = 0; i < 6; ++i) {
		r[2] = i;
		memcpy(r + 3, info + 2 + 13 * i, 13);
		hid_write_packet_n(r, 0);
	}
}

/* Returns only if the engine was not entered: the upstream status for the host. */
static uint8_t handoff(uint32_t size, uint32_t crc)
{
	static struct zc_ram_receiver_args args;
	struct ota_worker w;
	memset(&args, 0, sizeof(args));
	int reason = ota_prepare(&w, &args.base, ota_now() + 2000000u);
	if (reason)
		return reason == OTA_FLASH ? ZC_OTA_FLASH_ERROR : reason == OTA_TIMEOUT ? ZC_OTA_TIMEOUT : ZC_OTA_ERROR;
	if (zc_usb_ota_handoff(&args.usb) || !ota_bus_idle())
		return ZC_OTA_ERROR;
	args.base.session = k_uptime_get_32() | 0x80000000u;
	args.base.image_len = size;
	args.base.crc32 = crc;
	args.base.id = ZC_RAM_RECEIVER_ID;
	/* From here the engine feeds the hardware watchdog. -ENODEV: no task watchdog in this build. */
	int err = zc_wd_takeover();
	if (err && err != -ENODEV)
		return ZC_OTA_ERROR;
	(void)irq_lock();
	esb_disable(); /* radio quiet; zc_enter_ram masks every interrupt line and the tick */
	zc_enter_ram(&args.base, w.src, w.len, w.entry, sizeof(args));
}

static uint8_t begin(const uint8_t *p)
{
	uint32_t size = sys_get_le32(p + 2), crc = sys_get_le32(p + 6);
	uint16_t total = sys_get_be16(p + 10), base = sys_get_be16(p + 61);
	if (p[12] != 1)
		return ZC_OTA_ERROR;
	if (size <= 0x1000 || size > ZC_SLOT_BYTES || total != (size + ZC_OTA_DATA - 1) / ZC_OTA_DATA ||
	    (base && base != 0x10000 >> 12))
		return ZC_OTA_SIZE_ERROR;
	if (strncmp((const char *)p + 13, CONFIG_BOARD_TARGET, ZC_BOARD_MAX - 1))
		return ZC_OTA_BOARD_MISMATCH;
	/* Refused during a tracker OTA, pairing, a channel change or data collection. */
	if (esb_radio_operation_begin())
		return ZC_OTA_ERROR;
	handing_off = true;
	uint8_t status = handoff(size, crc);
	handing_off = false;
	esb_radio_operation_end();
	return status;
}

/* Called from the HID work item; DATA also from the USB callback, and ignored here. */
void receiver_ota_process_hid(const uint8_t *p, size_t len)
{
	if (len != 64 || p[1] != RECEIVER_OTA_ID)
		return;
	if (p[0] == QUERY_INFO) {
		fw_info();
	} else if (p[0] == BEGIN) {
		uint8_t r[16] = {STATUS, RECEIVER_OTA_ID, begin(p)};
		r[10] = 1;
		hid_write_packet_n(r, 0);
	}
}
