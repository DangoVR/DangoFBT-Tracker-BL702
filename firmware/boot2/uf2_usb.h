#ifndef BOOT2_UF2_USB_H
#define BOOT2_UF2_USB_H

#include <stdint.h>

/* boot2_uf2_run() modes; any other value is a timed window in ms. */
#define BOOT2_UF2_FOREVER  0u           /* no valid app: never returns */
#define BOOT2_UF2_EXPLICIT 0xFFFFFFFFu  /* stay while a USB host is present */

/*
 * Serve the UF2 drive. Returns when the mode's time is up or the host has gone, so the caller can
 * boot the app. A completed file resets the board (or copies boot2, then resets) instead.
 */
void boot2_uf2_run(uint32_t mode, int noapp);
void boot2_usb_shutdown(void);

#endif
