#ifndef ZC_RAM_IMAGE_H
#define ZC_RAM_IMAGE_H

#include <stdint.h>
#include <stddef.h>

/* Local OTAW header (little endian words; not transmitted). */
#define ZC_RAM_REGION       0x68000u
#define ZC_RAM_REGION_SIZE  0x10000u
#define ZC_RAM_HEADER_SIZE  64u
#define ZC_RAM_MAGIC        0x5741544fu
#define ZC_RAM_FORMAT       2u  /* 2: CRC32 image check, esb_ota.py packets */
#define ZC_RAM_LOAD         0x42014000u
#define ZC_RAM_EXEC         0x22014000u
#define ZC_RAM_ARGS_ADDR    0x4202f000u
#define ZC_RAM_STACK_TOP    0x42030000u /* transition only */
#define ZC_RAM_CFG_BYTES    84u
#define ZC_APP_SLOT         0x10000u
#define ZC_APP_MAX          (ZC_RAM_REGION - ZC_APP_SLOT)
/* Header byte 52 (formerly reserved, zero): the role the region's engine serves. */
#define ZC_RAM_ROLE_TRACKER  0u
#define ZC_RAM_ROLE_RECEIVER 1u
#define ZC_RAM_RECEIVER_ID   0xfeu /* esb_ota.py RECEIVER_OTA_ID, zc_ram_args.id for the receiver */

struct zc_ram_header {
    uint32_t magic, format, len, load, entry;
    uint8_t sha[32], role, reserved[11];
};
struct zc_ram_args {
    uint32_t session, image_len, crc32;  /* zlib CRC32 of the whole image */
    uint8_t reserved[28], id, rf, addr[5], cfg_len, cfg[128];
};
_Static_assert(sizeof(struct zc_ram_header) == 64, "OTAW layout");
_Static_assert(offsetof(struct zc_ram_args, cfg) == 48 && sizeof(struct zc_ram_args) == 176,
               "RAM entry ABI");
/* Receiver engine: the USB device the app enumerated (firmware/platform/src/zc_usb.c), kept as is. */
struct zc_ram_usb {
    uint8_t in_ep, out_ep, dev_len, reserved; /* HID interrupt endpoint addresses, device descriptor length */
    uint16_t cfg_len;                         /* full configuration descriptor */
    uint8_t desc[250];                        /* device descriptor, then configuration descriptor */
};
struct zc_ram_receiver_args { struct zc_ram_args base; struct zc_ram_usb usb; };
_Static_assert(sizeof(struct zc_ram_receiver_args) == 432 &&
               ZC_RAM_ARGS_ADDR + sizeof(struct zc_ram_receiver_args) <= ZC_RAM_STACK_TOP, "receiver RAM entry ABI");

#ifdef ZC_IN_RAM_WORKER
#include "zc_wire.h"
#define SECTOR 4096u
#define PAGE 256u
uint32_t worker_us(void);
void progress(void);
_Noreturn void worker_reset(void);
uint32_t idle_us(void); /* since the last progress() */
/* Transport-neutral update core (update.c). */
enum { UPDATE_CHECKED, UPDATE_HASH, UPDATE_FLASH, UPDATE_FORMAT };
uint32_t update_crc32(const uint8_t *p, unsigned n);
int update_consume(uint32_t off, const uint8_t *p, unsigned n, uint32_t len);
int update_verify(const struct zc_ram_args *a, bool staged);
int update_commit(const struct zc_ram_args *a);
/* Tracker transport (radio.c). */
int radio_init(const struct zc_ram_args *a);
int radio_turn(const uint8_t status[11], uint8_t reply[ZC_BODY_MAX]);
int flash_init(const struct zc_ram_args *a);
int flash_erase_sector(uint32_t addr);
int flash_page(uint32_t addr, const uint8_t *data, uint32_t len);
int flash_readback(uint32_t addr, uint8_t *data, uint32_t len);
/* Receiver transport (usb.c): HID reports on the app's endpoints, minimal EP0. */
#define USB_LOST (-2) /* bus reset: the host's handle is gone */
int usb_init(const struct zc_ram_usb *u);
int usb_poll(uint8_t out[64]); /* OUT report length, -1 if none, or USB_LOST */
void usb_send(const uint8_t in[64]); /* latest report wins until the endpoint is free */
bool usb_sent(void);
/* Endpoint-level controller access (usbhw.c; a host model in the tests). Event bits are USB_INT_STS bits. */
#define USBHW_RESET   (1u << 1)
#define USBHW_SETUP   (1u << 5)
#define USBHW_EP0_IN  (1u << 7)
#define USBHW_EP0_OUT (1u << 9)
void usbhw_init(void);
uint32_t usbhw_events(void); /* read and clear */
bool usbhw_busy(unsigned ep); /* armed transfer not yet completed by the host */
unsigned usbhw_rx_count(unsigned ep);
void usbhw_read(unsigned ep, uint8_t *p, unsigned n);
void usbhw_write(unsigned ep, const uint8_t *p, unsigned n); /* load the FIFO and arm IN */
void usbhw_arm(unsigned ep); /* ready for OUT/SETUP (EP0: also the status stage) */
void usbhw_stall0(void);
#endif
#endif
