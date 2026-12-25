#ifndef DANGOFBT_DOCK_H
#define DANGOFBT_DOCK_H

pico_board_cmake_set(PICO_PLATFORM, rp2350)
#define PICO_RP2350A 1
#define PICO_BOOT_STAGE2_CHOOSE_W25Q080 1
#define PICO_FLASH_SPI_CLKDIV 2
pico_board_cmake_set_default(PICO_FLASH_SIZE_BYTES, (2 * 1024 * 1024))
#define PICO_FLASH_SIZE_BYTES (2 * 1024 * 1024)

#define DOCK_SBU_MASK 0xffffu
#define DOCK_DIR_MASK ((1u << 28) | (1u << 29))
#define DOCK_SDA 26
#define DOCK_SCL 27
#define DOCK_LED 25
#endif
