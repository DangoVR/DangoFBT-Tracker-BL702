#pragma once

/* Both hooks run in the CDC task. Setup precedes enumeration. The second
 * hook reconciles the app console with the current main-port DTR level
 * after USB messages, and periodically in case a notification was lost. */
void zc_usb_control_start(void);
void zc_usb_control_step(void);
