/*
	SlimeVR Code is placed under the MIT license
	Copyright (c) 2025 SlimeVR Contributors
*/
#include "esb_ota_flash.h"
#ifndef OTA_BEGIN_TEST
#include "bflb_flash.h"
/* Body length from the running image's boot header (not mapped for XIP). */
uint32_t ota_image_size(void)
{
    uint8_t n[4];
    if (bflb_flash_read(0x10000u + 0x78, n, sizeof(n))) return 0;
    uint32_t body = ota_le32(n);
    return body && body <= ZC_SLOT_BYTES - 0x1000 ? body + 0x1000 : 0;
}
#endif
#if OTA_RAM
#include "tinycrypt/sha256.h"
#include <string.h>
#ifndef OTA_BEGIN_TEST
#include "bflb_sflash.h"
#include "bl702_memorymap.h"
#include "hardware/dma_reg.h"
#include "FreeRTOS.h"
#include "task.h"

uint32_t ota_now(void) { return (uint32_t)bflb_mtimer_get_time_us(); }

bool ota_bus_idle(void)
{
    return (getreg32(DMA_BASE + DMA_ENBLDCHNS_OFFSET) & DMA_ENABLEDCHANNELS_MASK) == 0;
}
#endif

/* Validate before reading even the first binary byte. Subtract before
 * comparing to avoid wrapping an offset from a damaged local header. */
static int check_region(const uint8_t *h, struct ota_worker *w, uint32_t deadline)
{
    if (!h || memcmp(h, "OTAW", 4) || ota_le32(h+4) != ZC_RAM_FORMAT || ota_le32(h+12) != ZC_RAM_LOAD)
        return OTA_BAD_REGION;
    uint32_t n = ota_le32(h+8), entry = ota_le32(h+16);
    if (n < 2 || n > ZC_RAM_REGION_SIZE - ZC_RAM_HEADER_SIZE || (entry & 1) ||
        entry < ZC_RAM_EXEC || entry - ZC_RAM_EXEC > n - 2) return OTA_BAD_REGION;
    if (h[52] != OTA_REGION_ROLE) return OTA_BAD_REGION; /* a region for the other role */
    for (unsigned i = 53; i < ZC_RAM_HEADER_SIZE; ++i) if (h[i]) return OTA_BAD_REGION;
    const uint8_t *binary = h + ZC_RAM_HEADER_SIZE;
    uint32_t entry_offset = entry - ZC_RAM_EXEC;
    if ((binary[entry_offset] & 3) == 3 && n - entry_offset < 4) return OTA_BAD_REGION;
    struct tc_sha256_state_struct sha;
    uint8_t digest[32];
    tc_sha256_init(&sha);
    for (uint32_t i = 0; i < n;) {
        if ((int32_t)(deadline - ota_now()) <= 0) return OTA_TIMEOUT;
        uint32_t take = n-i > 512 ? 512 : n-i;
        tc_sha256_update(&sha, binary+i, take);
        i += take;
#ifndef OTA_BEGIN_TEST
        if (i < n && !(i % 4096)) vTaskDelay(1); /* let lower priority tasks service the board */
#endif
    }
    tc_sha256_final(digest, &sha);
    if (memcmp(digest, h+20, 32)) return OTA_BAD_REGION;
    *w = (struct ota_worker){binary, n, entry};
    return OTA_OK;
}

int ota_prepare(struct ota_worker *w, struct zc_ram_args *args, uint32_t deadline)
{
    /* The boot header is not mapped at XIP_BASE. Translate the physical
     * address using the mapping currently programmed into SF_CTRL. */
    uint32_t offset = bflb_flash_get_image_offset();
    if (offset > ZC_RAM_REGION || bflb_flash_get_size() < (ZC_RAM_REGION + ZC_RAM_REGION_SIZE)) return OTA_BAD_REGION;
    const uint8_t *h = (const uint8_t *)(FLASH_XIP_BASE + ZC_RAM_REGION - offset);
    int reason = check_region(h, w, deadline);
    if (reason) return reason;
    uint8_t *cfg;
    uint32_t len;
    bflb_flash_get_cfg(&cfg, &len);
    _Static_assert(sizeof(spi_flash_cfg_type) == ZC_RAM_CFG_BYTES && ZC_RAM_CFG_BYTES <= sizeof(args->cfg),
                   "RAM updater and tracker flash configuration sizes differ");
    if (!cfg || len != sizeof(spi_flash_cfg_type)) return OTA_FLASH;
    args->cfg_len = len;
    memcpy(args->cfg, cfg, len);
    return OTA_OK;
}
#endif
