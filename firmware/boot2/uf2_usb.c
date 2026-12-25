/*
 * DangoFBT boot2 UF2 drive on BL702: CherryUSB mass storage (polled SCSI, so every flash operation
 * runs from the main loop), the uf2.c port hooks, entry/exit timing, LEDs and the boot2 self-copy.
 */
#include "bflb_sp_port.h"
#if BFLB_SP_BOOT2_SUPPORT_USB_IAP
#include "bflb_sp_common.h"
#include "bflb_efuse.h"
#include "bflb_gpio.h"
#include "bflb_irq.h"
#include "bflb_mtimer.h"
#include "bl702_glb.h"
#include "bl702_irq.h"
#include "hardware/usb_v1_reg.h"
#include "usbd_core.h"
#include "usbd_msc.h"
#include "uf2.h"
#include "uf2_usb.h"

/*
 * Not the app's endpoint numbers (CDC 0x81/0x02/0x83, HID 0x84/0x05). The drive gets the USB address the app just
 * had. With the app's serial port open at the reset and the drive on 0x81, the host's first read failed without a
 * token reaching the board (macOS behind a USB 2.0 hub, about nine entries in ten); on 0x86 it did not in twelve.
 */
#define MSC_IN_EP  0x86
#define MSC_OUT_EP 0x07
#define USBD_VID   0xFFFF
#define USBD_PID   0xFFFF
#define USB_CONFIG_SIZE (9 + MSC_DESCRIPTOR_LEN)

#define UF2_HOST_GONE_MS   3000  /* no SOF for this long: host unplugged, suspended or off */
#define UF2_HOST_WAIT_MS   10000 /* explicit entry: time for a host to configure the drive */
#define UF2_IDLE_MS        10000 /* timed window: stay this long after the last UF2 block */
#define UF2_SETTLE_MS      500   /* let the host see the last CSW before reset or self-copy */
#define UF2_REATTACH_MAX   3     /* bus re-attaches per drive session after a transport reset from the host */

#ifdef BOOT2_UF2_PCB2
#define UF2_BOARD "DangoFBT-Receiver PCB2"
#elif defined(BOOT2_UF2_BL702S)
#define UF2_BOARD "DangoFBT-Tracker BL702S"
#else
#define UF2_BOARD "DangoFBT M0sense"
#endif

const char uf2_info_txt[] = "UF2 Bootloader DangoFBT boot2 " BFLB_BOOT2_VER "\r\n"
                            "Model: " UF2_BOARD "\r\n"
                            "Board-ID: DangoFBT\r\n"
                            "Family: 0x11de784a\r\n"
                            "Windows: app 0x10000-0x67fff, OTA engine 0x68000-0x77fff, boot2 0x0-0xdfff\r\n";

static const uint8_t device_descriptor[] = {
    USB_DEVICE_DESCRIPTOR_INIT(USB_2_0, 0x00, 0x00, 0x00, USBD_VID, USBD_PID, 0x0100, 0x01)
};

static const uint8_t config_descriptor[] = {
    USB_CONFIG_DESCRIPTOR_INIT(USB_CONFIG_SIZE, 0x01, 0x01, USB_CONFIG_BUS_POWERED, 100),
    MSC_DESCRIPTOR_INIT(0x00, MSC_OUT_EP, MSC_IN_EP, 64, 0x02)
};

static const uint8_t device_quality_descriptor[] = {
    0x0a, USB_DESCRIPTOR_TYPE_DEVICE_QUALIFIER, 0x00, 0x02, 0x00, 0x00, 0x00, 0x40, 0x00, 0x00,
};

/* Per-chip serial (boot2 prefix "B" + chip ID), so hosts keep one identity per board. */
static char serial_string[14] = "B000000000000";

static const char *string_descriptors[] = {
    (const char[]){ 0x09, 0x04 },
    "DangoFBT",
    "DangoFBT UF2",
    serial_string,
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

static const char *string_descriptor_callback(uint8_t speed, uint8_t index)
{
    return index < 4 ? string_descriptors[index] : NULL;
}

static const struct usb_descriptor msc_descriptor = {
    .device_descriptor_callback = device_descriptor_callback,
    .config_descriptor_callback = config_descriptor_callback,
    .device_quality_descriptor_callback = device_quality_descriptor_callback,
    .string_descriptor_callback = string_descriptor_callback
};

static volatile uint8_t usb_configured;
static volatile uint8_t bot_reset; /* the host sent a Bulk-Only Mass Storage Reset */
static uint8_t usb_init_done;
static struct usbd_interface msc_intf;
static int (*msc_class_request)(uint8_t busid, struct usb_setup_packet *setup, uint8_t **data, uint32_t *len);

static int uf2_class_request(uint8_t busid, struct usb_setup_packet *setup, uint8_t **data, uint32_t *len)
{
    if (setup->bRequest == MSC_REQUEST_RESET) {
        bot_reset = 1;
    }
    return msc_class_request(busid, setup, data, len);
}

/* Main-loop state, updated from the polled SCSI write path. */
static uint32_t last_block_ms;
static uint8_t block_seen, led_activity, failed;
static enum uf2_result pending;
static uint32_t pending_ms;

static void usbd_event_handler(uint8_t busid, uint8_t event)
{
    if (event == USBD_EVENT_RESET) {
        usb_configured = 0;
    } else if (event == USBD_EVENT_CONFIGURED) {
        usb_configured = 1;
    }
}

void usbd_msc_get_cap(uint8_t busid, uint8_t lun, uint32_t *block_num, uint32_t *block_size)
{
    *block_num = UF2_DISK_SECTORS;
    *block_size = 512;
}

int usbd_msc_sector_read(uint8_t busid, uint8_t lun, uint32_t sector, uint8_t *buffer, uint32_t length)
{
    for (uint32_t i = 0; i < length / 512; i++) {
        uf2_read_sector(sector + i, buffer + 512 * i);
    }
    return 0;
}

int usbd_msc_sector_write(uint8_t busid, uint8_t lun, uint32_t sector, uint8_t *buffer, uint32_t length)
{
    if (pending != UF2_IGNORED) {
        return 0; /* a finished file is being committed: a replayed block must not restart the staging */
    }
    for (uint32_t i = 0; i < length / 512; i++) {
        enum uf2_result r = uf2_write_block(buffer + 512 * i);

        if (r == UF2_IGNORED) {
            continue;
        }
        last_block_ms = bflb_mtimer_get_time_ms();
        block_seen = 1;
        led_activity = 1;
        if (r == UF2_DONE_APP || r == UF2_DONE_BOOT2) {
            pending = r;
            pending_ms = last_block_ms;
        } else if (r == UF2_BAD_BOOT2 || r == UF2_FLASH_ERROR || r == UF2_REJECTED) {
            failed = 1;
        }
    }
    return 0; /* the host never sees an error: a refused file simply does not reset the board */
}

int uf2_port_erase(uint32_t addr, uint32_t len)
{
    return bflb_flash_erase(addr, len);
}

static int uf2_verify(uint32_t addr, const uint8_t *img, uint32_t len);

/* Program and read back. boot2 also checks the app body SHA-256 at boot (uf2.py writes the real hash). */
int uf2_port_write(uint32_t addr, const uint8_t *data, uint32_t len)
{
    return bflb_flash_write(addr, (uint8_t *)data, len) || uf2_verify(addr, data, len);
}

uint32_t uf2_port_crc32(const uint8_t *data, uint32_t len)
{
    return BFLB_Soft_CRC32((void *)data, len);
}

void uf2_port_sha256(const uint8_t *data, uint32_t len, uint8_t out[32])
{
    bflb_sha_init(sha, SHA_MODE_SHA256);
    bflb_sha256_start(sha, &ctx_sha256);
    bflb_sha256_update(sha, &ctx_sha256, data, len);
    bflb_sha256_finish(sha, &ctx_sha256, out);
}

static void usb_serial_from_chipid(void)
{
    static const char hex[] = "0123456789ABCDEF";
    uint8_t id[8] = { 0 };

    bflb_efuse_get_chipid(id);
    for (int i = 0; i < 6; i++) {
        serial_string[1 + 2 * i] = hex[id[i] >> 4];
        serial_string[2 + 2 * i] = hex[id[i] & 0xf];
    }
}

/*
 * Fully stop USB before jumping to the app, so the app never starts with a live USB controller or
 * interrupt (left by the drive or by the ROM downloader after a soft reset) and the host sees a
 * disconnect. Safe when boot2 never started USB.
 */
int usb_dc_deinit(uint8_t busid);

void boot2_usb_shutdown(void)
{
    bflb_irq_disable(BL702_IRQ_USB);
    if (usb_init_done) {
        usbd_deinitialize(0);
    } else {
        usb_dc_deinit(0); /* register-only: USB_EN off, D+ pull-up (GLB_USB_ENUM) off */
    }
    usb_init_done = 0;
    usb_configured = 0;
    arch_delay_ms(50);
}

/* Read back [addr, addr + len) and compare with img. TCM only: flash 0x0.. may be blank. */
static int ATTR_TCM_SECTION __attribute__((noinline)) uf2_verify(uint32_t addr, const uint8_t *img, uint32_t len)
{
    uint8_t buf[256];

    while (len) {
        uint32_t n = len < sizeof(buf) ? len : sizeof(buf);

        if (bflb_flash_read(addr, buf, n)) {
            return -1;
        }
        for (uint32_t i = 0; i < n; i++) {
            if (buf[i] != img[i]) {
                return -1;
            }
        }
        addr += n;
        img += n;
        len -= n;
    }
    return 0;
}

/*
 * Copy a checked boot2 image to 0x0..0xDFFF and reset. Runs from ITCM with interrupts off: boot2's
 * own XIP code is erased underneath it. The erase starts with sector 0, the body is programmed and
 * verified first and the boot header last, so a power cut leaves either the old header gone (the ROM
 * then has nothing to boot; hold SW0 for ROM ISP) or a complete new image.
 */
static void ATTR_TCM_SECTION __attribute__((noinline, noreturn)) uf2_commit_boot2(const uint8_t *img, uint32_t len)
{
    uint32_t head = len < UF2_SECTOR ? len : UF2_SECTOR;

    __asm volatile("csrci mstatus, 8" ::: "memory");
    for (int attempt = 0; attempt < 3; attempt++) {
        if (bflb_flash_erase(0, UF2_BOOT2_END)) {
            continue;
        }
        if (len > UF2_SECTOR && (bflb_flash_write(UF2_SECTOR, (uint8_t *)img + UF2_SECTOR, len - UF2_SECTOR) ||
                                 uf2_verify(UF2_SECTOR, img + UF2_SECTOR, len - UF2_SECTOR))) {
            continue;
        }
        if (bflb_flash_write(0, (uint8_t *)img, head) == 0 && uf2_verify(0, img, head) == 0) {
            break;
        }
    }
    /* SW0 pressed during the copy: wait (bounded, raw GLB input register, nothing from flash) until GPIO28
     * has read low for a while so the reset does not land in ROM ISP. */
    for (uint32_t spins = 0, low = 0; low < 100000u && spins < 20000000u; spins++) {
        low = (*(volatile uint32_t *)0x40000180u & (1u << 28)) ? 0 : low + 1;
    }
    GLB_SW_POR_Reset();
    for (;;) {
    }
}

static uint32_t led_ms;

/* GPIO28 is the BOOT strap on every BL702: a reset while SW0 holds it high enters ROM ISP. Wait until it has
 * read low for 20 ms (at most 10 s), like the app's resets. */
static void uf2_wait_boot_strap_release(void)
{
    struct bflb_device_s *gpio = bflb_device_get_by_name("gpio");
    uint32_t start = bflb_mtimer_get_time_ms(), low_since = start;

    bflb_gpio_init(gpio, 28, GPIO_INPUT | GPIO_FLOAT | GPIO_SMT_EN | GPIO_DRV_0);
    for (uint32_t now = start; now - start < 10000; now = bflb_mtimer_get_time_ms()) {
        boot2_wdt_feed();
        if (bflb_gpio_read(gpio, 28)) {
            low_since = now;
        } else if (now - low_since >= 20) {
            return;
        }
    }
}

static void led_update(int noapp, uint32_t now)
{
    if (failed) { /* refused file or flash error: green blinks, blue off */
        boot2_led_set((now / 125) & 1, 0);
        return;
    }
    if (led_activity) { /* blue blinks at 8 Hz while blocks arrive */
        led_activity = 0;
        led_ms = now;
    }
    boot2_led_set(noapp, now - led_ms < 250 ? (now / 64) & 1 : 1);
}

void boot2_uf2_run(uint32_t mode, int noapp)
{
    uint32_t start = bflb_mtimer_get_time_ms(), now = start, alive_ms = 0, host_ms = 0, frame = 0xFFFFFFFFu;
    uint32_t deadline = start + (mode == BOOT2_UF2_EXPLICIT ? UF2_HOST_WAIT_MS : mode);
    uint8_t host_seen = 0, reattached = 0;

    /* The UART loader and UF2 never own the arena simultaneously. */
    _Static_assert(sizeof(g_malloc_buf) >= BFLB_BOOT2_READBUF_SIZE + UF2_RAM_SIZE, "UF2 staging overlaps media buffer");
    bflb_irq_disable(uartx->irq_num);
    uf2_init(g_malloc_buf + sizeof(g_malloc_buf) - UF2_RAM_SIZE);
    block_seen = failed = 0;
    pending = UF2_IGNORED;
    led_ms = start - 1000;

    if (!usb_init_done) {
        hal_boot2_debug_usb_port_init();
        usb_serial_from_chipid();
        usbd_desc_register(0, &msc_descriptor);
        usbd_add_interface(0, usbd_msc_init_intf(0, &msc_intf, MSC_OUT_EP, MSC_IN_EP));
        msc_class_request = msc_intf.class_interface_handler;
        msc_intf.class_interface_handler = uf2_class_request;
        /* A reset request left from an earlier drive session in this boot belonged to the enumeration that
         * boot2_usb_shutdown ended. Served now it would only use up one of this session's re-attaches. */
        bot_reset = 0;
        usbd_initialize(0, 0, usbd_event_handler);
        usb_init_done = 1;
    }

    while (1) {
        boot2_wdt_feed(); /* every way out of this loop below is bounded in time */
        usbd_msc_polling(0);
        now = bflb_mtimer_get_time_ms();

        uint32_t f = getreg32(USB_BASE + USB_FRAME_NO_OFFSET) & USB_STS_FRAME_NO_MASK;
        if (f != frame) { /* SOFs arrive every 1 ms while a host drives the bus */
            frame = f;
            alive_ms = now;
        }
        if (usb_configured && now - alive_ms < UF2_HOST_GONE_MS) {
            host_seen = 1;
            host_ms = alive_ms; /* last SOF: the host-gone clock starts there, not 3 s later */
        }

        if (pending != UF2_IGNORED && now - pending_ms >= UF2_SETTLE_MS) {
            boot2_usb_shutdown();
            uf2_wait_boot_strap_release();
            if (pending == UF2_DONE_BOOT2) {
                uint32_t len;
                const uint8_t *img = uf2_boot2_image(&len);
                if (uf2_check_boot2(img, len) == 0) { /* re-checked right before 0x0 is erased */
                    uf2_commit_boot2(img, len);
                }
            }
            GLB_SW_POR_Reset();
        }
        /*
         * The host lost its place in the command stream (a read of its own failed) and asked for a transport reset.
         * The reply it did not collect is still armed, and this controller cannot take an armed IN packet back: only
         * a bus reset clears RDY. The class driver also stops reading commands after this request. So leave the bus
         * and come back: the host enumerates again, and the bus reset leaves the endpoints empty.
         */
        if (bot_reset && reattached < UF2_REATTACH_MAX) {
            reattached++;
            arch_delay_ms(20); /* the request's status stage and the two CLEAR_FEATUREs that follow it */
            usbd_deinitialize(0);
            usb_configured = 0;
            arch_delay_ms(100);
            bot_reset = 0;
            usbd_initialize(0, 0, usbd_event_handler);
        }
        led_update(noapp, now);
        if (mode == BOOT2_UF2_FOREVER || pending != UF2_IGNORED) {
            continue;
        }
        /* Explicit: stay while the host is there. Timed: stay for the window, longer while files arrive. */
        if (mode == BOOT2_UF2_EXPLICIT && host_seen) {
            deadline = host_ms + UF2_HOST_GONE_MS;
        }
        if (block_seen && (int32_t)(last_block_ms + UF2_IDLE_MS - deadline) > 0) {
            deadline = last_block_ms + UF2_IDLE_MS;
        }
        if ((int32_t)(now - deadline) >= 0 || (host_seen && now - host_ms >= UF2_HOST_GONE_MS)) {
            break;
        }
    }
    boot2_led_set(0, 0);
}
#endif
