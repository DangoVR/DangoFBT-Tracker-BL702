/* Subset of Zephyr's usb_ch9.h used by the fork's usb.c (descriptor templates only). */
#ifndef ZCOMPAT_USB_USB_CH9_H_
#define ZCOMPAT_USB_USB_CH9_H_
#include <stdint.h>
#include <zephyr/sys/byteorder.h>

struct usb_device_descriptor {
    uint8_t bLength;
    uint8_t bDescriptorType;
    uint16_t bcdUSB;
    uint8_t bDeviceClass;
    uint8_t bDeviceSubClass;
    uint8_t bDeviceProtocol;
    uint8_t bMaxPacketSize0;
    uint16_t idVendor;
    uint16_t idProduct;
    uint16_t bcdDevice;
    uint8_t iManufacturer;
    uint8_t iProduct;
    uint8_t iSerialNumber;
    uint8_t bNumConfigurations;
} __attribute__((packed));

#define USB_DESC_DEVICE 1
#define USB_DESC_CONFIGURATION 2
#define USB_DESC_STRING 3
#define USB_SRN_2_0 0x0200
#define USB_BCC_MISCELLANEOUS 0xEF
#define USB_CONTROL_EP_MPS 64
#define USB_BCD_DRN 0x0100
#endif
