#include "zc_ram_image.h"
#include <stdbool.h>
#include <string.h>

/* Tracker RAM engine: pulls esb_ota.py DATA packets from the receiver over the radio (radio.c). */
static uint32_t le32(const uint8_t *p) {
    return p[0] | (uint32_t)p[1]<<8 | (uint32_t)p[2]<<16 | (uint32_t)p[3]<<24;
}
static unsigned le16(const uint8_t *p) { return p[0] | (unsigned)p[1]<<8; }
static bool control(const uint8_t *r, int len, const uint8_t *st, uint8_t op, int n) {
    return len == n && r[0] == op && !memcmp(r+1, st+1, 6);
}

_Noreturn void worker_main(const struct zc_ram_args *a) {
#ifndef RAM_MODEL
    if ((uintptr_t)a != ZC_RAM_ARGS_ADDR) worker_reset();
#endif
    if (!a->session || a->rf > 15 || a->id > 15 || radio_init(a)) worker_reset();
    uint8_t st[11] = {ZC_STATUS,a->id,ZC_WIRE_VERSION};
    for (unsigned i=0; i<4; ++i) st[3+i] = a->session >> (8*i);
    uint8_t reply[ZC_BODY_MAX];
    const unsigned total = (a->image_len + ZC_OTA_DATA - 1) / ZC_OTA_DATA;
    unsigned next = 0;
    uint8_t status = ZC_OTA_RECEIVING;
    if (a->image_len <= SECTOR || a->image_len > ZC_APP_MAX) status = ZC_OTA_SIZE_ERROR;
    else if (flash_init(a)) status = ZC_OTA_FLASH_ERROR;
    progress();
    /* Back-to-back request/response with the receiver, which serves only us. */
    while (zc_ota_status_pulls(status)) {
        if (idle_us() >= 20000000) { status = ZC_OTA_TIMEOUT; break; }
        st[7] = status; st[8] = next; st[9] = next>>8;
        int len = radio_turn(st, reply);
        if (control(reply, len, st, ZC_ABORT, 8)) { status = ZC_OTA_ERROR; break; }
        if (status == ZC_OTA_VERIFY_OK) {
            if (!control(reply, len, st, ZC_ACTIVATE, 7)) continue;
            status = update_commit(a) ? ZC_OTA_FLASH_ERROR : ZC_OTA_COMPLETE;
            break;
        }
        uint32_t off = next*ZC_OTA_DATA;
        unsigned n = a->image_len-off;
        if (n > ZC_OTA_DATA) n = ZC_OTA_DATA;
        if (len != 8+(int)n || reply[0] != ZC_CHUNK || reply[1] != a->id || le16(reply+2) != next ||
            le32(reply+4+n) != update_crc32(reply, 4+n)) continue;
        int err = update_consume(off, reply+4, n, a->image_len);
        if (err) { status = err == UPDATE_FORMAT ? ZC_OTA_SIZE_ERROR : ZC_OTA_FLASH_ERROR; break; }
        progress();
        if (++next == total) {
            err = update_verify(a, true);
            status = err == UPDATE_CHECKED ? ZC_OTA_VERIFY_OK : err == UPDATE_HASH ? ZC_OTA_VERIFY_FAIL : ZC_OTA_FLASH_ERROR;
            progress(); /* VERIFY_OK waits up to 20 s for ACTIVATE */
        }
    }
    st[7] = status; st[8] = next; st[9] = next>>8;
    for (int i=0; i<3; ++i) radio_turn(st, reply);
    worker_reset();
}
