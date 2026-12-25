/* Minimal USB CDC ACM console for the M0sense (BL702 full-speed device). */
#include <stdarg.h>
#include <stdio.h>
#include <string.h>

#include "usbd_core.h"
#include "usbd_cdc_acm.h"

#include "FreeRTOS.h"
#include "task.h"
#include "bflb_mtimer.h"

#include "usb_console.h"

#define CDC_IN_EP       0x81
#define CDC_OUT_EP      0x02
#define CDC_INT_EP      0x83
#define CDC_MAX_MPS     64

#define USBD_VID        0x1209 /* pid.codes test VID */
#define USBD_PID        0x7020
#define USBD_MAX_POWER  100
#define USB_CONFIG_SIZE (9 + CDC_ACM_DESCRIPTOR_LEN)

#ifndef USB_CONSOLE_PRODUCT
#define USB_CONSOLE_PRODUCT "M0sense probe"
#endif

static char serial_string[20] = "000000000000";

static const uint8_t device_descriptor[] = {
    USB_DEVICE_DESCRIPTOR_INIT(USB_2_0, 0xEF, 0x02, 0x01, USBD_VID, USBD_PID, 0x0100, 0x01)
};

static const uint8_t config_descriptor[] = {
    USB_CONFIG_DESCRIPTOR_INIT(USB_CONFIG_SIZE, 0x02, 0x01, USB_CONFIG_BUS_POWERED, USBD_MAX_POWER),
    CDC_ACM_DESCRIPTOR_INIT(0x00, CDC_INT_EP, CDC_OUT_EP, CDC_IN_EP, CDC_MAX_MPS, 0x02)
};

static const uint8_t device_quality_descriptor[] = {
    0x0a, USB_DESCRIPTOR_TYPE_DEVICE_QUALIFIER, 0x00, 0x02, 0x00, 0x00, 0x00, 0x40, 0x00, 0x00,
};

static const uint8_t *device_descriptor_callback(uint8_t speed)
{
    return device_descriptor;
}

static const uint8_t *config_descriptor_callback(uint8_t speed)
{
    return config_descriptor;
}

static const uint8_t *device_quality_descriptor_callback(uint8_t speed)
{
    return device_quality_descriptor;
}

static const char langid[] = { 0x09, 0x04 };

static const char *string_descriptor_callback(uint8_t speed, uint8_t index)
{
    switch (index) {
        case 0:
            return langid;
        case 1:
            return "DangoFBT";
        case 2:
            return USB_CONSOLE_PRODUCT;
        case 3:
            return serial_string;
        default:
            return NULL;
    }
}

static const struct usb_descriptor cdc_descriptor = {
    .device_descriptor_callback = device_descriptor_callback,
    .config_descriptor_callback = config_descriptor_callback,
    .device_quality_descriptor_callback = device_quality_descriptor_callback,
    .string_descriptor_callback = string_descriptor_callback
};

static USB_NOCACHE_RAM_SECTION USB_MEM_ALIGNX uint8_t read_buffer[64];
static USB_NOCACHE_RAM_SECTION USB_MEM_ALIGNX uint8_t write_buffer[512];

static volatile bool configured;
static volatile bool suspended;
static volatile bool dtr;
static volatile bool tx_busy;
static volatile uint8_t rx_fifo[64];
static volatile uint8_t rx_head, rx_tail;

static void usbd_event_handler(uint8_t busid, uint8_t event)
{
    switch (event) {
        case USBD_EVENT_RESET:
        case USBD_EVENT_DISCONNECTED:
            configured = false;
            dtr = false;
            tx_busy = false;
            break;
        case USBD_EVENT_SUSPEND:
            suspended = true;
            break;
        case USBD_EVENT_RESUME:
            suspended = false;
            break;
        case USBD_EVENT_CONFIGURED:
            suspended = false;
            configured = true;
            tx_busy = false;
            usbd_ep_start_read(busid, CDC_OUT_EP, read_buffer, sizeof(read_buffer));
            break;
        default:
            break;
    }
}

/* Bouffalo flash tool's "reboot to downloader" request, matched across packet boundaries. */
static const char iap_magic[] = "BOUFFALOLAB5555RESET";
static uint8_t iap_match;
static volatile bool iap_requested;

bool usb_console_iap_requested(void)
{
    return iap_requested;
}

static void bulk_out(uint8_t busid, uint8_t ep, uint32_t nbytes)
{
    for (uint32_t i = 0; i < nbytes; i++) {
        uint8_t c = read_buffer[i];
        if (c == (uint8_t)iap_magic[iap_match]) {
            if (++iap_match == sizeof(iap_magic) - 1) {
                iap_requested = true;
                iap_match = 0;
            }
        } else {
            iap_match = (c == (uint8_t)iap_magic[0]) ? 1 : 0;
        }
    }
    for (uint32_t i = 0; i < nbytes; i++) {
        uint8_t next = (uint8_t)((rx_head + 1) % sizeof(rx_fifo));
        if (next != rx_tail) {
            rx_fifo[rx_head] = read_buffer[i];
            rx_head = next;
        }
    }
    usbd_ep_start_read(busid, CDC_OUT_EP, read_buffer, sizeof(read_buffer));
}

static void bulk_in(uint8_t busid, uint8_t ep, uint32_t nbytes)
{
    if ((nbytes % CDC_MAX_MPS) == 0 && nbytes) {
        usbd_ep_start_write(busid, CDC_IN_EP, NULL, 0);
    } else {
        tx_busy = false;
    }
}

static struct usbd_endpoint out_ep = { .ep_addr = CDC_OUT_EP, .ep_cb = bulk_out };
static struct usbd_endpoint in_ep = { .ep_addr = CDC_IN_EP, .ep_cb = bulk_in };
static struct usbd_interface intf0;
static struct usbd_interface intf1;

void usbd_cdc_acm_set_dtr(uint8_t busid, uint8_t intf, bool d)
{
    dtr = d;
}

void usb_console_init(const uint8_t mac[6])
{
    snprintf(serial_string, sizeof(serial_string), "%02X%02X%02X%02X%02X%02X",
             mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
    usbd_desc_register(0, &cdc_descriptor);
    usbd_add_interface(0, usbd_cdc_acm_init_intf(0, &intf0));
    usbd_add_interface(0, usbd_cdc_acm_init_intf(0, &intf1));
    usbd_add_endpoint(0, &out_ep);
    usbd_add_endpoint(0, &in_ep);
    usbd_initialize(0, 0, usbd_event_handler);
}

bool usb_console_ready(void)
{
    return configured && !suspended && dtr;
}

int usb_console_getc(void)
{
    if (rx_head == rx_tail) {
        return -1;
    }
    uint8_t c = rx_fifo[rx_tail];
    rx_tail = (uint8_t)((rx_tail + 1) % sizeof(rx_fifo));
    return c;
}

/* Single task writer. The caller retains queued records if the endpoint is busy. */
bool usb_console_try_write(const char *data, unsigned len)
{
    if (!usb_console_ready() || tx_busy || !len || len > sizeof(write_buffer))
        return false;
    memcpy(write_buffer, data, len);
    tx_busy = true;
    if (usbd_ep_start_write(0, CDC_IN_EP, write_buffer, len) != 0) {
        tx_busy = false;
        return false;
    }
    return true;
}

/* Single-writer only: call from one task. Drops output when no host is listening. */
void usb_console_printf(const char *fmt, ...)
{
    va_list ap;
    uint32_t start;
    int len;

    if (!usb_console_ready()) {
        return;
    }
    start = (uint32_t)bflb_mtimer_get_time_ms();
    while (tx_busy) {
        if ((uint32_t)bflb_mtimer_get_time_ms() - start > 100) {
            tx_busy = false; /* host stopped reading; drop */
            return;
        }
        vTaskDelay(1);
    }
    va_start(ap, fmt);
    len = vsnprintf((char *)write_buffer, sizeof(write_buffer), fmt, ap);
    va_end(ap);
    if (len <= 0) {
        return;
    }
    if (len >= (int)sizeof(write_buffer)) {
        len = sizeof(write_buffer) - 1;
    }
    tx_busy = true;
    if (usbd_ep_start_write(0, CDC_IN_EP, write_buffer, (uint32_t)len) != 0) {
        tx_busy = false;
    }
}
