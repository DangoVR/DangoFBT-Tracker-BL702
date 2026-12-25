/*
	SlimeVR Code is placed under the MIT license
	Copyright (c) 2025 SlimeVR Contributors
*/
#pragma once
#include <stdbool.h>
#include <stdint.h>

#include "zc_wire.h"

/* Local reasons; the STATUS frame carries the matching upstream code and the reason as detail. */
enum ota_reason { OTA_OK, OTA_DISABLED, OTA_BAD_REGION, OTA_FORMAT, OTA_BUSY,
                  OTA_TIMEOUT, OTA_FLASH, OTA_HASH, OTA_CANCELLED, OTA_VERSION, OTA_BOARD };
/* Size of the running image (boot header + body), as in its .bin/.uf2. */
uint32_t ota_image_size(void);
static inline uint32_t ota_le32(const uint8_t *p)
{
    return (uint32_t)p[0] | (uint32_t)p[1] << 8 | (uint32_t)p[2] << 16 | (uint32_t)p[3] << 24;
}
/* Upstream 66-byte FW_INFO packet, sent as six 13-byte chunks from info + 2 (the last carries zeros).
 * Bootloader "none" (boot2 is not an upstream type), OTA protocol 1, flash base 0x10000.
 * Byte 65 is crc8 (poly 0x07, init 0) over bytes 0..64 with byte 0 = 0x22 and byte 1 = the target id,
 * as the upstream receiver builds it; SlimeNRF-Helper rejects the info without it. */
static inline void ota_fw_info(uint8_t info[2 + 6 * 13], uint8_t id, uint8_t major, uint8_t minor, uint8_t patch,
                               unsigned year, unsigned month, unsigned day, unsigned hour, unsigned min,
                               unsigned sec, uint32_t size, const char *board)
{
    uint32_t dt = (uint32_t)(year - 2020) << 25 | (uint32_t)month << 21 | (uint32_t)day << 16 |
                  (uint32_t)hour << 11 | (uint32_t)min << 5 | (uint32_t)sec / 2;
    for (unsigned i = 0; i < 2 + 6 * 13; ++i) info[i] = 0;
    info[2] = major;
    info[3] = minor;
    info[4] = patch;
    for (unsigned k = 0; k < 4; ++k) {
        info[5 + k] = dt >> (24 - 8 * k);  /* big endian */
        info[9 + k] = size >> (8 * k);     /* little endian */
    }
    info[14] = 1;
    for (unsigned i = 0; i < ZC_BOARD_MAX - 1 && board[i]; ++i) info[15 + i] = board[i];
    info[64] = 0x10000 >> 12;              /* flash base >> 12, big endian at 63 */
    info[0] = 0x22;                        /* upstream ESB FW_INFO packet type */
    info[1] = id;
    uint8_t crc = 0;
    for (unsigned i = 0; i < 65; ++i) {
        crc ^= info[i];
        for (unsigned b = 0; b < 8; ++b) crc = crc & 0x80 ? (uint8_t)(crc << 1 ^ 0x07) : (uint8_t)(crc << 1);
    }
    info[65] = crc;
}

#if OTA_RAM
#include "zc_ram_image.h"
#ifndef OTA_REGION_ROLE /* OTAW header byte 52 this app accepts */
#define OTA_REGION_ROLE ZC_RAM_ROLE_TRACKER
#endif
struct ota_worker { const uint8_t *src; uint32_t len, entry; };
int ota_prepare(struct ota_worker *w, struct zc_ram_args *args, uint32_t deadline);
uint32_t ota_now(void);
bool ota_bus_idle(void);
void zc_enter_ram(const struct zc_ram_args *args, const uint8_t *src, uint32_t len,
                  uint32_t entry, uint32_t args_size) __attribute__((noreturn));
#endif
