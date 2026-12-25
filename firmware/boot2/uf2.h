/*
 * DangoFBT boot2 UF2 drive: UF2 block handling and the emulated FAT volume.
 * Plain C with no SDK dependencies: boot2 (uf2_usb.c) and the host test
 * (tests/uf2_test.c) build the same uf2.c and provide the uf2_port_* hooks.
 */
#ifndef BOOT2_UF2_H
#define BOOT2_UF2_H

#include <stdint.h>

#define UF2_FAMILY_BL702 0x11DE784Au /* microsoft/uf2 uf2families.json "M0SENSE BL702" */

/* Writable flash windows (BL702, 512 KB). 0xE000..0xFFFF and 0x78000.. are never written. */
#define UF2_BOOT2_END   0x0E000u /* 0x0..0xDFFF boot2: staged in RAM, checked, then copied */
#define UF2_APP_BASE    0x10000u /* 0x10000..0x67FFF app (boot header sector written last) */
#define UF2_REGION_BASE 0x68000u /* 0x68000..0x77FFF RAM OTA engine region (OTAW, written last) */
#define UF2_REGION_END  0x78000u
#define UF2_SECTOR      0x1000u
#define UF2_MAX_BLOCKS  2048u

/* RAM the caller hands to uf2_init(): boot2 staging buffer plus the two held header sectors. */
#define UF2_RAM_SIZE (UF2_BOOT2_END + 2 * UF2_SECTOR)

/* Emulated FAT16 volume: 4 MB of 512-byte sectors. */
#define UF2_DISK_SECTORS 8192u
#define UF2_VOLUME_LABEL "BL702BOOT  " /* 11 chars, space padded */

enum uf2_result {
    UF2_IGNORED,     /* not one of our UF2 blocks (FAT/metadata writes, other families) */
    UF2_REJECTED,    /* our family, but malformed or outside the writable windows */
    UF2_ACCEPTED,    /* stored; file not complete yet */
    UF2_DUPLICATE,   /* block number already stored in this file */
    UF2_DONE_APP,    /* file complete, held header sectors written: reset into the app (later blocks: IGNORED) */
    UF2_DONE_BOOT2,  /* file complete, staged boot2 passed every check: commit it (later blocks: IGNORED) */
    UF2_BAD_BOOT2,   /* file complete, staged boot2 failed a check: 0x0 untouched */
    UF2_FLASH_ERROR, /* erase/program failed; the file was dropped */
};

void uf2_init(uint8_t *ram);
/* One 512-byte sector written by the host. */
enum uf2_result uf2_write_block(const uint8_t *block);
/* The staged boot2 image (valid after UF2_DONE_BOOT2): first byte at flash 0x0. */
const uint8_t *uf2_boot2_image(uint32_t *len);
/* BL702 boot header checks as the ROM does them, plus the real body SHA-256. 0 = good. */
int uf2_check_boot2(const uint8_t *img, uint32_t len);
/* One 512-byte sector of the emulated volume. */
void uf2_read_sector(uint32_t lba, uint8_t *buf);

/* Port hooks. */
int uf2_port_erase(uint32_t addr, uint32_t len);
int uf2_port_write(uint32_t addr, const uint8_t *data, uint32_t len);
uint32_t uf2_port_crc32(const uint8_t *data, uint32_t len);
void uf2_port_sha256(const uint8_t *data, uint32_t len, uint8_t out[32]);
extern const char uf2_info_txt[]; /* INFO_UF2.TXT contents, at most 512 bytes */

#endif
