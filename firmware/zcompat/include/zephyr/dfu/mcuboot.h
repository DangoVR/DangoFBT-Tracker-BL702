/* No MCUboot on BL702 (boot2 IAP); the running image is always confirmed. */
#ifndef ZC_ZEPHYR_DFU_MCUBOOT_H
#define ZC_ZEPHYR_DFU_MCUBOOT_H
#include <stdbool.h>
static inline bool boot_is_img_confirmed(void) { return true; }
static inline int boot_write_img_confirmed(void) { return 0; }
#endif
