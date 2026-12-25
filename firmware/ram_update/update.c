#include "zc_ram_image.h"
#include "tinycrypt/sha256.h"
#include <stdbool.h>
#include <string.h>

/* Update core shared by both RAM engines (tracker.c: radio, receiver.c: USB).
 * Image bytes arrive as esb_ota.py DATA packets: packet seq holds bytes
 * [seq*60, seq*60+60). The first sector is staged in RAM and written last. */
static uint8_t header[SECTOR] __attribute__((aligned(4)));
static uint8_t page[PAGE] __attribute__((aligned(4))), check[PAGE] __attribute__((aligned(4)));
static uint32_t last_progress;

/* Feed the hardware watchdog (the app left it running) and the 20 s idle timer. */
void progress(void) {
    last_progress = worker_us();
#ifndef RAM_MODEL
    *(volatile uint16_t *)0x4000a59c = 0xbaba;
    *(volatile uint16_t *)0x4000a5a0 = 0xeb10;
    *(volatile uint32_t *)0x4000a598 |= 1;
#endif
}
uint32_t idle_us(void) { return worker_us() - last_progress; }
static uint32_t le32(const uint8_t *p) {
    return p[0] | (uint32_t)p[1]<<8 | (uint32_t)p[2]<<16 | (uint32_t)p[3]<<24;
}
/* zlib CRC32 in pieces: start with ~0, finish with ~. */
static uint32_t crc_update(uint32_t c, const uint8_t *p, unsigned n) {
    while (n--) {
        c ^= *p++;
        for (unsigned i=0; i<8; ++i) c = (c>>1) ^ ((0u-(c&1)) & 0xedb88320u);
    }
    return c;
}
uint32_t update_crc32(const uint8_t *p, unsigned n) { return ~crc_update(~0u, p, n); }
static bool header_ok(uint32_t len) {
    uint32_t cfg = le32(header + 0x74), crc = le32(header + 0xac);
    if (memcmp(header, "BFNP", 4) || le32(header+0x80) != SECTOR ||
        le32(header+0x78) != len-SECTOR || le32(header+0x7c) != 0x23000000 ||
        (cfg & 0x50f) != 0x100) return false; /* BL702 flat XIP app */
    /* Reject the SDK's hash-ignored placeholder before invalidating anything. */
    if ((cfg & (1u<<17)) && le32(header+0x84) == 0xdeadbeef) return false;
    return ((cfg & (1u<<16)) && crc == 0xdeadbeef) || crc == update_crc32(header, 0xac);
}
static int store(uint32_t off, const uint8_t *p, unsigned n) {
    if (flash_page(ZC_APP_SLOT+off, p, n) || flash_readback(ZC_APP_SLOT+off, check, n) ||
        memcmp(check, p, n)) return UPDATE_FLASH;
    progress();
    return 0;
}
/* Bytes arrive strictly in order. Pages are written once complete. */
int update_consume(uint32_t off, const uint8_t *p, unsigned n, uint32_t len) {
    while (n) {
        unsigned take = n;
        if (off < SECTOR) {
            if (take > SECTOR-off) take = SECTOR-off;
            memcpy(header+off, p, take);
            if (off+take == SECTOR) {
                if (!header_ok(len)) return UPDATE_FORMAT;
                /* Invalidate the old image before any of its body changes. */
                if (flash_erase_sector(ZC_APP_SLOT) || flash_readback(ZC_APP_SLOT, check, 4) ||
                    le32(check) != UINT32_MAX) return UPDATE_FLASH;
            }
        } else {
            unsigned pos = off % PAGE;
            if (take > PAGE-pos) take = PAGE-pos;
            memcpy(page + pos, p, take);
            if (pos+take == PAGE || off+take == len) {
                uint32_t pageoff = off - pos;
                if (!(pageoff % SECTOR) && flash_erase_sector(ZC_APP_SLOT+pageoff)) return UPDATE_FLASH;
                int err = store(pageoff, page, pos+take);
                if (err) return err;
            }
        }
        off += take; p += take; n -= take;
    }
    return 0;
}
/* CRC32 of the whole image (what esb_ota.py sent in BEGIN) and the boot
 * header's body SHA-256 (what boot2 checks). Before commit the first sector
 * comes from RAM; after it, every byte is read back from flash. */
int update_verify(const struct zc_ram_args *a, bool staged) {
    struct tc_sha256_state_struct body;
    uint8_t sum[32];
    uint32_t crc = ~0u;
    tc_sha256_init(&body);
    for (uint32_t off=0; off<a->image_len; off+=PAGE) {
        uint32_t n = a->image_len-off;
        if (n > PAGE) n = PAGE;
        const uint8_t *p = check;
        if (staged && off<SECTOR) p = header+off;
        else if (flash_readback(ZC_APP_SLOT+off, check, n)) return UPDATE_FLASH;
        crc = crc_update(crc, p, n);
        if (off>=SECTOR) tc_sha256_update(&body, p, n);
        progress();
    }
    tc_sha256_final(sum, &body);
    return ~crc != a->crc32 || memcmp(sum, header+0x84, 32) ? UPDATE_HASH : UPDATE_CHECKED;
}
int update_commit(const struct zc_ram_args *a) {
    int err;
    for (unsigned off=4; off<SECTOR; ) {
        unsigned n = PAGE - off % PAGE;
        if ((err = store(off, header+off, n))) goto failed;
        off += n;
    }
    for (unsigned off=0; off<SECTOR; off+=PAGE) {
        unsigned skip = off ? 0 : 4;
        if (flash_readback(ZC_APP_SLOT+off, check, PAGE) ||
            (!off && le32(check) != UINT32_MAX) ||
            memcmp(check+skip, header+off+skip, PAGE-skip)) { err = UPDATE_FLASH; goto failed; }
        progress();
    }
    err = store(0, header, 4); /* boot magic last */
    if (!err) err = update_verify(a, false);
    if (!err) return 0;
failed:
    (void)flash_erase_sector(ZC_APP_SLOT);
    return err;
}
