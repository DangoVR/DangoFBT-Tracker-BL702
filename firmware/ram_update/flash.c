#include "zc_ram_image.h"
#include <stdbool.h>
#include <string.h>

#ifndef RAM_MODEL
#include "bl702_romdriver.h"
static spi_flash_cfg_type cfg __attribute__((aligned(4)));
_Static_assert(sizeof(cfg) == ZC_RAM_CFG_BYTES, "flash config ABI");

int flash_init(const struct zc_ram_args *a) {
    if (a->cfg_len != sizeof(cfg)) return -1;
    memcpy(&cfg, a->cfg, sizeof(cfg));
    if (cfg.sector_size != SECTOR/1024 || cfg.page_size != PAGE) return -1;
    /* Leave the SF controller on its system bus, physical offset zero.
     * No cached reads; no need to restore the app's mapping before POR. */
    uint32_t offset;
    return RomDriver_XIP_SFlash_State_Save(&cfg, &offset);
}
static int erase(uint32_t addr, uint32_t end) { return RomDriver_SFlash_Erase(&cfg, addr, end); }
static int write_page(uint32_t addr, const uint8_t *p, uint32_t n) {
    return RomDriver_SFlash_Program(&cfg, cfg.io_mode & 15, addr, (uint8_t *)p, n);
}
static int read_sf(uint32_t addr, uint8_t *p, uint32_t n) {
    return RomDriver_SFlash_Read(&cfg, cfg.io_mode & 15, 0, addr, p, n);
}
_Noreturn void worker_reset(void) {
    __asm volatile("csrci mstatus,8" ::: "memory");
    /* GPIO28 is the BOOT strap on every BL702: a reset while it reads high enters ROM ISP. Wait until it
     * has read low for 20 ms (at most 10 s), feeding the watchdog, as the app's resets do. */
    volatile uint32_t *gpio_in = (volatile uint32_t *)0x40000180u; /* GLB_GPIO_CFGCTL30 */
    uint32_t start = worker_us(), low_since = start;
    for (uint32_t now = start; now - start < 10000000u; now = worker_us()) {
        progress();
        if (*gpio_in & (1u << 28)) {
            low_since = now;
        } else if (now - low_since >= 20000u) {
            break;
        }
    }
    RomDriver_GLB_SW_POR_Reset();
    for (;;) {} /* takeover WDT remains armed */
}
#else
extern int erase(uint32_t, uint32_t);
extern int write_page(uint32_t, const uint8_t *, uint32_t);
extern int read_sf(uint32_t, uint8_t *, uint32_t);
#endif

static bool inside(uint32_t addr, uint32_t n) {
    return n && addr >= ZC_APP_SLOT && addr < ZC_RAM_REGION && n <= ZC_RAM_REGION - addr;
}
int flash_erase_sector(uint32_t addr) {
    if (!inside(addr, SECTOR) || addr % SECTOR) return -1;
    return erase(addr, addr + SECTOR - 1); /* ROM takes inclusive end */
}
int flash_page(uint32_t addr, const uint8_t *data, uint32_t n) {
    if (!inside(addr, n) || n > PAGE - addr % PAGE) return -1;
    return write_page(addr, data, n);
}
int flash_readback(uint32_t addr, uint8_t *data, uint32_t n) {
    if (!inside(addr, n)) return -1;
    return read_sf(addr, data, n);
}
