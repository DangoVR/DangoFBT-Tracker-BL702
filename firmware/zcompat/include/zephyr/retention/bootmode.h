/* Zephyr retention boot mode: no MCUboot serial recovery on BL702. */
#ifndef ZC_ZEPHYR_RETENTION_BOOTMODE_H
#define ZC_ZEPHYR_RETENTION_BOOTMODE_H
enum BOOT_MODE_TYPES { BOOT_MODE_TYPE_NORMAL = 0x00, BOOT_MODE_TYPE_BOOTLOADER };
static inline int bootmode_set(unsigned char boot_mode) { (void)boot_mode; return -88; }
static inline int bootmode_check(unsigned char boot_mode) { (void)boot_mode; return 0; }
static inline int bootmode_clear(void) { return 0; }
#endif
