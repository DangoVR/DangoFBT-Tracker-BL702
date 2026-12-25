#include "dock.h"
#include "hardware/flash.h"
#include "hardware/sync.h"
#include <string.h>

#if !PICO_NO_FLASH
#define OFFSET (PICO_FLASH_SIZE_BYTES - FLASH_SECTOR_SIZE)
#define TAG 0x314f4956u  // VIO1
static const uint32_t *const record = (const uint32_t *)(XIP_BASE + OFFSET);
#endif

void calibration_load(void) {
#if !PICO_NO_FLASH
    if (record[0] == TAG && record[1] == ~record[2]) {
        vio.reference_mv = record[1];
        vio.measured_mv = record[1] >> 16;
    }
#endif
}

bool calibration_save(uint16_t nominal, uint16_t measured) {
#if PICO_NO_FLASH
    return false;
#else
    // One externally measured point. Erased or incomplete records are ignored.
    uint32_t pair = nominal | ((uint32_t)measured << 16);
    uint32_t page[FLASH_PAGE_SIZE / 4] = {TAG, pair, ~pair};
    if (!memcmp(page, record, 12)) return true;
    // Single core, no other bus master accessing flash during calibration.
    uint32_t irq = save_and_disable_interrupts();
    flash_range_erase(OFFSET, FLASH_SECTOR_SIZE);
    flash_range_program(OFFSET, (const uint8_t *)page, sizeof page);
    restore_interrupts(irq);
    return !memcmp(page, record, sizeof page);
#endif
}
