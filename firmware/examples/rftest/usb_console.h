#ifndef USB_CONSOLE_H
#define USB_CONSOLE_H

#include <stdbool.h>
#include <stdint.h>

void usb_console_init(const uint8_t mac[6]);
bool usb_console_ready(void);
bool usb_console_try_write(const char *data, unsigned len);
int usb_console_getc(void);
bool usb_console_iap_requested(void);
void usb_console_printf(const char *fmt, ...) __attribute__((format(printf, 1, 2)));

#endif
