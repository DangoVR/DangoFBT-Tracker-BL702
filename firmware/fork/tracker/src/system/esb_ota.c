/*
	SlimeVR Code is placed under the MIT license
	Copyright (c) 2025 SlimeVR Contributors

	Permission is hereby granted, free of charge, to any person obtaining a copy
	of this software and associated documentation files (the "Software"), to deal
	in the Software without restriction, including without limitation the rights
	to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
	copies of the Software, and to permit persons to whom the Software is
	furnished to do so, subject to the following conditions:

	The above copyright notice and this permission notice shall be included in
	all copies or substantial portions of the Software.

	THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
	IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
	FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
	AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
	LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
	OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN
	THE SOFTWARE.
*/
/* The app answers QUERY with FW_INFO and negotiates BEGIN. All packet and
 * flash work after handoff belongs to the RAM image (firmware/ram_update). The
 * receiver turns these frames into the upstream esb_ota.py HID reports. */
#include "esb_ota.h"
#include "esb_ota_flash.h"
#include <string.h>
#include <errno.h>
#ifndef OTA_BEGIN_TEST
#include "connection/connection.h"
#include "build_defines.h"
#if OTA_RAM
#include "sensor/sensor.h"
#include <zephyr/sys/atomic.h>
#include "zc_slot.h"
#include "zc_watchdog.h"
#endif
#endif

static const uint8_t upstream_status[] = {
    [OTA_OK] = ZC_OTA_READY, [OTA_DISABLED] = ZC_OTA_ERROR, [OTA_BAD_REGION] = ZC_OTA_ERROR,
    [OTA_FORMAT] = ZC_OTA_SIZE_ERROR, [OTA_BUSY] = ZC_OTA_ERROR, [OTA_TIMEOUT] = ZC_OTA_TIMEOUT,
    [OTA_FLASH] = ZC_OTA_FLASH_ERROR, [OTA_HASH] = ZC_OTA_VERIFY_FAIL, [OTA_CANCELLED] = ZC_OTA_ERROR,
    [OTA_VERSION] = ZC_OTA_ERROR, [OTA_BOARD] = ZC_OTA_BOARD_MISMATCH,
};

/* Preserve the most recent result even after its STATUS has been submitted:
 * a repeated BEGIN must not restart a stopped transfer. */
static uint8_t result[11], reply[11], info_left;
static bool dirty;
#if OTA_RAM
_Static_assert(sizeof(struct zc_ram_args) == 176 && offsetof(struct zc_ram_args, cfg) == 48,
               "unexpected RAM updater argument layout");
static struct zc_ram_args args;
static uint32_t begin_us;
static bool pending_sent;
static atomic_t busy; /* only the connection task writes */
#endif

static void status(const uint8_t prefix[7], uint8_t reason, bool remember)
{
    memmove(reply, prefix, 7);
    reply[0] = ZC_STATUS;
    reply[2] = ZC_WIRE_VERSION;
    reply[7] = upstream_status[reason];
    reply[8] = reply[9] = 0;
    reply[10] = reason;
    if (remember) memcpy(result, reply, sizeof(result));
    dirty = true;
}

/* Upstream FW_INFO (esb_ota.py parse_fw_info), sent as the same six 13-byte
 * chunks the receiver puts into HID reports. */
static void info_chunk(unsigned i, uint8_t out[16])
{
    uint8_t info[2 + 6 * 13];
    static uint32_t size; /* the running image cannot change; read the header from flash once */
    if (!size) size = ota_image_size();
    ota_fw_info(info, connection_get_id(), FW_VERSION_MAJOR, FW_VERSION_MINOR, FW_VERSION_PATCH, BUILD_YEAR, BUILD_MONTH,
                BUILD_DAY, BUILD_HOUR, BUILD_MIN, BUILD_SEC, size, CONFIG_BOARD_TARGET);
    out[0] = ZC_INFO;
    out[1] = connection_get_id();
    out[2] = i;
    memcpy(out + 3, info + 2 + 13 * i, 13);
}

uint8_t zc_ota_frame(uint8_t out[16])
{
    if (dirty) {
        memcpy(out, reply, sizeof(reply));
        return sizeof(reply);
    }
    for (unsigned i = 0; i < 6; ++i)
        if (info_left & 1u << i) {
            info_chunk(i, out);
            return 16;
        }
    return 0;
}
void zc_ota_frame_sent(uint8_t n)
{
    if (n != sizeof(reply)) {
        info_left &= info_left - 1;
        return;
    }
#if OTA_RAM
    if (dirty && !memcmp(reply, result, 11) && reply[7] == ZC_OTA_READY) pending_sent = true;
#endif
    dirty = false;
}

bool esb_ota_is_active(void)
{
#if OTA_RAM
    return atomic_get(&busy) != 0;
#else
    return false;
#endif
}

void esb_ota_process_rx_packet(const uint8_t *p, size_t n)
{
    if (!p || n < 3 || p[1] >= 16 || p[1] != connection_get_id() || p[2] != ZC_WIRE_VERSION) return;
    if (p[0] == ZC_QUERY) {
        info_left = 0x3f;
        return;
    }
    if (n < 7 || !ota_le32(p+3)) return;
    bool same = result[0] && p[1] == result[1] && !memcmp(p+3, result+3, 4);
    if (p[0] == ZC_ABORT) {
#if OTA_RAM
        if (same && esb_ota_is_active() && n == 8) {
            atomic_clear(&busy);
            status(p, OTA_CANCELLED, true);
        }
#endif
        return;
    }
    if (p[0] != ZC_BEGIN) return;
    if (same) {
        memcpy(reply, result, sizeof(reply));
        dirty = true;
        return;
    }
    if (n != ZC_BEGIN_LEN || ota_le32(p+7) <= 4096 || ota_le32(p+7) > ZC_SLOT_BYTES) {
        status(p, OTA_FORMAT, false);
        return;
    }
    if (strncmp((const char *)p + 15, CONFIG_BOARD_TARGET, ZC_BOARD_MAX)) {
        status(p, OTA_BOARD, false);
        return;
    }
#if OTA_RAM
    if (esb_ota_is_active()) { status(p, OTA_BUSY, false); return; }
    begin_us = ota_now();
    pending_sent = false;
    args.session = ota_le32(p+3);
    args.id = p[1];
    args.image_len = ota_le32(p+7);
    args.crc32 = ota_le32(p+11);
    status(p, OTA_OK, true);
    atomic_set(&busy, 1);
#else
    status(p, OTA_DISABLED, true);
#endif
}

#if OTA_RAM
/* Both tracker builds use polled sensor buses. No other task uses DMA.
 * Refuse an unexpected live channel rather than interrupt a transaction. */
static int handoff(void)
{
    struct ota_worker w;
    uint32_t deadline = begin_us + 19000000u;
    int32_t remaining = (int32_t)(deadline - ota_now());
    if (remaining <= 0) return OTA_TIMEOUT;
    /* -ENODEV: no task watchdog in this build (ZC_WATCHDOG=0 or the boot guard). */
    int err = zc_wd_wait(ZW_CONN, (remaining + 1000000u) / 1000u);
    if (err < 0 && err != -ENODEV) return err == -ETIMEDOUT ? OTA_TIMEOUT : OTA_BUSY;
    int reason = ota_prepare(&w, &args, deadline);
    if (reason) return reason;
    uint32_t now = ota_now();
    if ((int32_t)(deadline - now) <= 0) return OTA_TIMEOUT;
    /* Do not hold the short sensor/power critical section behind a busy radio. */
    if ((int32_t)(deadline - now) > 500000) deadline = now + 500000;
    err = main_imu_ota_suspend();
    if (err < 0) return err == -ETIMEDOUT ? OTA_TIMEOUT : OTA_BUSY;
    reason = OTA_BUSY;
    if (!ota_bus_idle()) goto resume_imu;
    reason = OTA_TIMEOUT;
    if ((int32_t)(deadline - ota_now()) <= 0) goto resume_imu;
    err = zc_radio_stop(deadline, &args.rf, args.addr);
    if (err < 0) { reason = err == -ETIMEDOUT ? OTA_TIMEOUT : OTA_BUSY; goto resume_imu; }
    if ((int32_t)(deadline - ota_now()) > 0) {
        reason = OTA_BUSY;
        if (args.rf < 16 && args.id == connection_get_id() && ota_bus_idle()) {
            err = zc_wd_takeover();
            if (!err || err == -ENODEV) zc_enter_ram(&args, w.src, w.len, w.entry, sizeof(args));
            if (err == -ETIMEDOUT) reason = OTA_TIMEOUT;
        }
    }
    zc_radio_resume();
resume_imu:
    main_imu_resume();
    return reason;
}
#endif

void esb_ota_service(void)
{
#if OTA_RAM
    if (esb_ota_is_active()) {
        if (!pending_sent && ota_now() - begin_us < 1000000u) return;
        int reason = !pending_sent ? OTA_TIMEOUT : args.id != connection_get_id() ? OTA_CANCELLED : handoff(); /* success never returns */
        atomic_clear(&busy);
        status(result, reason, true);
    }
#endif
}
