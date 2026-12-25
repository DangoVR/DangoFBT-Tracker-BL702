/*
 * flasher_bl702s: boot2 updater app for the BL702S tracker board (port of firmware/examples/usbtest, the
 * M0sense updater). Runs from the FW slot, so it can rewrite boot2 + partition tables
 * (0x0..0xFFFF) without the BOOT strap; tools/legacy/boot2_update.sh drives it.
 * LEDs (active low): idle = cycle GPIO0 -> GPIO14 -> GPIO1, 1 s each (colour check);
 * host session = GPIO14 solid.
 *
 * Origin (usbtest): reproduce boot2's USB IAP receive path (same CDC descriptors, same bulk_out/recv
 * buffering) on the same lhal USB v1 driver, with a RAM event trace readable over JTAG.
 *
 * Protocol (subset of the Bouffalo eflash loader framing: cmd, chk, len16, payload):
 *   sync: a packet of only 0x55 while not in command mode -> "OK"
 *   0x36: reply OK + len(4) + 4 bytes (like JEDEC ID); payload ignored
 *   0x21: reply OK, then reboot into boot2 USB IAP (HBN_RSV0 = "USB")
 *   other: reply "OK"
 * Trace: usb_trace[] ring (TRACE_N entries), usb_trace_idx = total events written.
 */
#include "bflb_efuse.h"
#include "bflb_mtimer.h"
#include "bflb_irq.h"
#include "board.h"
#include "bl702_glb.h"
#include "bl702_hbn.h"
#include "bflb_ef_ctrl.h"
#include "usbd_core.h"
#include "usbd_cdc_acm.h"
#include "bflb_gpio.h"

/* ---------------- LEDs (BL702S board: active low) ---------------- */
static const uint8_t led_pins[] = { GPIO_PIN_0, GPIO_PIN_14, GPIO_PIN_1 };
#define LED_N        (sizeof(led_pins) / sizeof(led_pins[0]))
#define LED_SESSION  1 /* index into led_pins: GPIO14 */
static struct bflb_device_s *led_gpio;
static volatile bool led_session;
static volatile bool led_manual; /* set by cmd 0x53: host drives the pins, no cycle */

static void led_only(int idx) /* idx < 0: all off */
{
    for (unsigned i = 0; i < LED_N; i++) {
        if ((int)i == idx) {
            bflb_gpio_reset(led_gpio, led_pins[i]);
        } else {
            bflb_gpio_set(led_gpio, led_pins[i]);
        }
    }
}

static void led_init(void)
{
    led_gpio = bflb_device_get_by_name("gpio");
    /* GPIO15 = BAT_SENSE_EN: board_init made it UART0 RX with a pull-up; float it. */
    bflb_gpio_init(led_gpio, GPIO_PIN_15, GPIO_INPUT | GPIO_FLOAT | GPIO_SMT_EN | GPIO_DRV_0);
    for (unsigned i = 0; i < LED_N; i++) {
        bflb_gpio_set(led_gpio, led_pins[i]);
        bflb_gpio_init(led_gpio, led_pins[i], GPIO_OUTPUT | GPIO_FLOAT | GPIO_SMT_EN | GPIO_DRV_0);
        bflb_gpio_set(led_gpio, led_pins[i]);
    }
}

static void led_tick(void) /* call from the busy loops */
{
    static int shown = -2;

    if (led_manual) {
        shown = -2;
        return;
    }
    int want = led_session ? LED_SESSION : (int)((bflb_mtimer_get_time_ms() / 1000) % LED_N);

    if (want != shown) {
        led_only(want);
        shown = want;
    }
}

#define CDC_IN_EP   0x81
#define CDC_OUT_EP  0x02
#define CDC_INT_EP  0x83
#define CDC_MAX_MPS 64
#define USBD_VID    0x1209
#define USBD_PID    0x7022

#define APP_MARK(v) (*(volatile uint32_t *)0x4000F10C = 0xA1000000u | (v))

/* ---------------- trace ---------------- */
#define TRACE_N 1024
struct trace_ev {
    uint32_t t_us;
    uint8_t tag;
    uint8_t ep;
    uint16_t seq;
    uint32_t a;
    uint32_t b;
};
volatile struct trace_ev usb_trace[TRACE_N];
volatile uint32_t usb_trace_idx;

void usb_v1_trace(uint8_t tag, uint8_t ep, uint32_t a, uint32_t b)
{
    uintptr_t flags = bflb_irq_save();
    uint32_t i = usb_trace_idx++;
    volatile struct trace_ev *e = &usb_trace[i % TRACE_N];
    e->t_us = (uint32_t)bflb_mtimer_get_time_us();
    e->tag = tag;
    e->ep = ep;
    e->seq = (uint16_t)i;
    e->a = a;
    e->b = b;
    bflb_irq_restore(flags);
}

/* app-level tags */
#define T_BULK_OUT  0x10 /* a=nbytes, b=rx_buf_len after | busy<<16 | handshake<<17 */
#define T_RECV_RET  0x11 /* a=rx_buf_len, b=datalen+4 */
#define T_SEND      0x12 /* a=len, b=first word */
#define T_SEND_DONE 0x13
#define T_EVENT     0x14 /* a=event */
#define T_BULK_IN   0x15 /* a=nbytes */
#define T_SYNC      0x16

/* ---------------- descriptors (same shape as boot2) ---------------- */
static const uint8_t device_descriptor[] = {
    USB_DEVICE_DESCRIPTOR_INIT(USB_2_0, 0xEF, 0x02, 0x01, USBD_VID, USBD_PID, 0x0100, 0x01)
};
static const uint8_t config_descriptor[] = {
    USB_CONFIG_DESCRIPTOR_INIT((9 + CDC_ACM_DESCRIPTOR_LEN), 0x02, 0x01, USB_CONFIG_BUS_POWERED, 100),
    CDC_ACM_DESCRIPTOR_INIT(0x00, CDC_INT_EP, CDC_OUT_EP, CDC_IN_EP, CDC_MAX_MPS, 0x02)
};
static const uint8_t device_quality_descriptor[] = { 0x0a, USB_DESCRIPTOR_TYPE_DEVICE_QUALIFIER, 0x00, 0x02, 0x00,
                                                     0x00, 0x00, 0x40, 0x00, 0x00 };
static char serial_string[20] = "T000000000000";
static const char langid[] = { 0x09, 0x04 };
static const char *string_descriptors[] = { langid, "DangoFBT", "DangoFBT BL702S flasher", serial_string };

static const uint8_t *device_descriptor_callback(uint8_t speed) { return device_descriptor; }
static const uint8_t *config_descriptor_callback(uint8_t speed) { return config_descriptor; }
static const uint8_t *device_quality_descriptor_callback(uint8_t speed) { return device_quality_descriptor; }
static const char *string_descriptor_callback(uint8_t speed, uint8_t index)
{
    return index > 3 ? NULL : string_descriptors[index];
}
static const struct usb_descriptor cdc_descriptor = {
    .device_descriptor_callback = device_descriptor_callback,
    .config_descriptor_callback = config_descriptor_callback,
    .device_quality_descriptor_callback = device_quality_descriptor_callback,
    .string_descriptor_callback = string_descriptor_callback,
};

/* ---------------- boot2-identical receive path ---------------- */
#define READBUF_SIZE (1024 * 16 + 8)
static uint8_t readbuf0[READBUF_SIZE], readbuf1[READBUF_SIZE];
static uint8_t *g_eflash_loader_readbuf[2] = { readbuf0, readbuf1 };
static volatile uint32_t g_rx_buf_index;
static volatile uint32_t g_rx_buf_len;

static volatile bool usb_handshake_flag;
static volatile bool usb_acm_ready_flag;
static volatile bool usb_configured_flag;
static volatile bool acm_tx_busy_flag;
static volatile bool acm_rx_busy_flag;
static volatile bool usb_sync_seen;
static USB_MEM_ALIGNX uint8_t usb_out_buff[CDC_MAX_MPS];
static USB_MEM_ALIGNX uint8_t usb_ok_buff[4];
static USB_MEM_ALIGNX uint8_t reply_buf[16];

volatile uint32_t stat_cmds, stat_bad, stat_timeouts;

static void usbd_event_handler(uint8_t busid, uint8_t event)
{
    usb_v1_trace(T_EVENT, 0, event, 0);
    switch (event) {
        case USBD_EVENT_RESET:
            usb_configured_flag = false;
            usb_acm_ready_flag = false;
            acm_tx_busy_flag = false;
            acm_rx_busy_flag = false;
            usb_handshake_flag = false;
            break;
        case USBD_EVENT_RESUME:
            usb_acm_ready_flag = usb_configured_flag;
            break;
        case USBD_EVENT_SUSPEND:
            usb_acm_ready_flag = false;
            acm_tx_busy_flag = false;
            acm_rx_busy_flag = false;
            usb_handshake_flag = false;
            break;
        case USBD_EVENT_CONFIGURED:
            usb_configured_flag = true;
            acm_rx_busy_flag = false;
            g_rx_buf_len = 0;
            usb_acm_ready_flag = true;
            break;
        default:
            break;
    }
}

static int all_sync(const uint8_t *buf, uint32_t len)
{
    if (len == 0) {
        return 0;
    }
    for (uint32_t i = 0; i < len; i++) {
        if (buf[i] != 0x55) {
            return 0;
        }
    }
    return 1;
}

static void trace_bulk_out(uint32_t nbytes)
{
    usb_v1_trace(T_BULK_OUT, 2, nbytes, g_rx_buf_len | (acm_rx_busy_flag << 16) | (usb_handshake_flag << 17));
}

void usbd_cdc_acm_bulk_out(uint8_t busid, uint8_t ep, uint32_t nbytes)
{
    if (usb_handshake_flag == false) {
        if (nbytes > 4 && all_sync(usb_out_buff, nbytes)) {
            usb_sync_seen = true;
        }
        trace_bulk_out(nbytes);
        usbd_ep_start_read(busid, CDC_OUT_EP, usb_out_buff, CDC_MAX_MPS);
        return;
    }
    if (g_rx_buf_len == 0 && nbytes > 0 && all_sync(usb_out_buff, nbytes)) {
        trace_bulk_out(nbytes | 0x80000000u);
        usbd_ep_start_read(busid, CDC_OUT_EP, usb_out_buff, CDC_MAX_MPS);
        return;
    }

    uint16_t datalen;
    uint8_t *buf = g_eflash_loader_readbuf[g_rx_buf_index];

    if (g_rx_buf_len + nbytes > READBUF_SIZE) {
        nbytes = READBUF_SIZE - g_rx_buf_len;
    }
    memcpy(buf + g_rx_buf_len, usb_out_buff, nbytes);
    g_rx_buf_len += nbytes;
    trace_bulk_out(nbytes);

    if (g_rx_buf_len < 4) {
        goto continue_exit;
    }
    datalen = buf[2] + (buf[3] << 8) + 4;
    if (g_rx_buf_len < datalen) {
        goto continue_exit;
    }
    acm_rx_busy_flag = false;
    return;

continue_exit:
    if (usb_acm_ready_flag == false) {
        return;
    }
    acm_rx_busy_flag = true;
    usbd_ep_start_read(0, CDC_OUT_EP, usb_out_buff, CDC_MAX_MPS);
}

void usbd_cdc_acm_bulk_in(uint8_t busid, uint8_t ep, uint32_t nbytes)
{
    usb_v1_trace(T_BULK_IN, 1, nbytes, 0);
    if (usb_acm_ready_flag == false) {
        return;
    }
    if ((nbytes % CDC_MAX_MPS) == 0 && nbytes) {
        usbd_ep_start_write(busid, CDC_IN_EP, NULL, 0);
    } else {
        acm_tx_busy_flag = false;
    }
}

static struct usbd_endpoint cdc_acm_out_ep = { .ep_addr = CDC_OUT_EP, .ep_cb = usbd_cdc_acm_bulk_out };
static struct usbd_endpoint cdc_acm_in_ep = { .ep_addr = CDC_IN_EP, .ep_cb = usbd_cdc_acm_bulk_in };
static struct usbd_interface intf0, intf1;

static void usb_send(uint8_t *buf, uint32_t len)
{
    if (usb_acm_ready_flag == false) {
        return;
    }
    usb_v1_trace(T_SEND, 1, len, *(uint32_t *)buf);
    acm_tx_busy_flag = true;
    usbd_ep_start_write(0, CDC_IN_EP, buf, len);
    while (acm_tx_busy_flag == true && usb_acm_ready_flag == true) {
    }
    usb_v1_trace(T_SEND_DONE, 1, acm_tx_busy_flag, usb_acm_ready_flag);
}

static uint8_t *usb_recv(uint32_t *recv_len, uint32_t timeout)
{
    uint8_t *ret = NULL;
    uint16_t datalen;
    uint8_t *buf = g_eflash_loader_readbuf[g_rx_buf_index];
    uint32_t t0 = bflb_mtimer_get_time_ms();

    while (1) {
        led_tick();
        if (bflb_mtimer_get_time_ms() - t0 > timeout) {
            *recv_len = 0;
            return NULL;
        }
        if (usb_acm_ready_flag == false || usb_handshake_flag == false) {
            *recv_len = 0;
            return NULL;
        }
        if (acm_rx_busy_flag == false) {
            break;
        }
    }
    datalen = buf[2] + (buf[3] << 8);
    usb_v1_trace(T_RECV_RET, 2, g_rx_buf_len, datalen + 4);
    if (datalen + 4 < g_rx_buf_len || datalen > READBUF_SIZE - 4) {
        *recv_len = 0;
        stat_bad++;
    } else {
        *recv_len = datalen + 4;
        ret = buf;
    }
    g_rx_buf_index = (g_rx_buf_index + 1) % 2;
    g_rx_buf_len = 0;
    acm_rx_busy_flag = true;
    usbd_ep_start_read(0, CDC_OUT_EP, usb_out_buff, CDC_MAX_MPS);
    return ret;
}

static int handshake_poll(uint32_t timeout)
{
    uint32_t t0 = bflb_mtimer_get_time_ms();

    usb_handshake_flag = false;
    usb_sync_seen = false;
    while (1) {
        led_tick();
        if (bflb_mtimer_get_time_ms() - t0 > timeout) {
            return -1;
        }
        if (usb_acm_ready_flag == false) {
            continue;
        }
        if (usb_sync_seen) {
            break;
        }
        if (acm_rx_busy_flag == false) {
            g_rx_buf_len = 0;
            acm_rx_busy_flag = true;
            if (usbd_ep_start_read(0, CDC_OUT_EP, usb_out_buff, CDC_MAX_MPS) != 0) {
                acm_rx_busy_flag = false;
            }
        }
    }
    usb_v1_trace(T_SYNC, 0, 0, 0);
    g_rx_buf_len = 0;
    usb_handshake_flag = true;
    usb_ok_buff[0] = 'O';
    usb_ok_buff[1] = 'K';
    usb_send(usb_ok_buff, 2);
    return 0;
}

/*
 * Boot2 updater commands (eflash-loader framing and replies, so tools/legacy/b2flash.py works):
 * boot2 runs XIP from flash 0x0 and cannot rewrite itself; this app runs XIP from the FW
 * partition, so it may rewrite boot2 and the partition tables. Writes are limited to
 * 0x0..0xFFFF so the running app is never touched.
 *   0x30 erase(start, end incl.)  0x31 write(addr, data...)  0x32 read(addr, len<=4096)
 *   0x3E sha256(addr, len)        0x22 plain reset
 */
#include "bflb_flash.h"
#include "bflb_sec_sha.h"
#define UPD_LIMIT 0x10000u

static uint8_t io_buf[4096 + 4];
static struct bflb_sha256_ctx_s sha_ctx;

static void reply_fail(uint16_t code)
{
    reply_buf[0] = 'F';
    reply_buf[1] = 'L';
    reply_buf[2] = code & 0xff;
    reply_buf[3] = code >> 8;
    usb_send(reply_buf, 4);
}

static void reply_ok(void)
{
    reply_buf[0] = 'O';
    reply_buf[1] = 'K';
    usb_send(reply_buf, 2);
}

static int flash_cmd(uint8_t *cmd, uint32_t len)
{
    uint8_t *p = cmd + 4;
    uint32_t plen = len - 4, a, b;

    switch (cmd[0]) {
        case 0x30: /* erase start..end inclusive */
            if (plen != 8) {
                reply_fail(0x0102);
                return 1;
            }
            memcpy(&a, p, 4);
            memcpy(&b, p + 4, 4);
            if (b < a || b >= UPD_LIMIT) {
                reply_fail(0x0103);
                return 1;
            }
            if (bflb_flash_erase(a, b - a + 1) != 0) {
                reply_fail(0x0104);
            } else {
                reply_ok();
            }
            return 1;
        case 0x31: /* write addr + data */
            if (plen <= 4) {
                reply_fail(0x0102);
                return 1;
            }
            memcpy(&a, p, 4);
            if (a + (plen - 4) > UPD_LIMIT) {
                reply_fail(0x0103);
                return 1;
            }
            if (bflb_flash_write(a, p + 4, plen - 4) != 0) {
                reply_fail(0x0105);
            } else {
                reply_ok();
            }
            return 1;
        case 0x32: /* read */
            if (plen != 8) {
                reply_fail(0x0102);
                return 1;
            }
            memcpy(&a, p, 4);
            memcpy(&b, p + 4, 4);
            if (b > 4096) {
                b = 4096;
            }
            io_buf[0] = 'O';
            io_buf[1] = 'K';
            io_buf[2] = b & 0xff;
            io_buf[3] = b >> 8;
            bflb_flash_read(a, io_buf + 4, b);
            usb_send(io_buf, b + 4);
            return 1;
        case 0x3E: { /* sha256 of flash range */
            struct bflb_device_s *sha = bflb_device_get_by_name("sha");
            if (plen != 8 || !sha) {
                reply_fail(0x0102);
                return 1;
            }
            memcpy(&a, p, 4);
            memcpy(&b, p + 4, 4);
            bflb_sha_init(sha, SHA_MODE_SHA256);
            bflb_sha256_start(sha, &sha_ctx);
            while (b) {
                uint32_t n = b > 4096 ? 4096 : b;
                bflb_flash_read(a, io_buf, n);
                bflb_sha256_update(sha, &sha_ctx, io_buf, n);
                a += n;
                b -= n;
            }
            io_buf[0] = 'O';
            io_buf[1] = 'K';
            io_buf[2] = 32;
            io_buf[3] = 0;
            bflb_sha256_finish(sha, &sha_ctx, io_buf + 4);
            usb_send(io_buf, 36);
            return 1;
        }
        case 0x42: /* MAC (b2flash asks for it): OK + len 10 + zeros */
            memset(io_buf, 0, 14);
            io_buf[0] = 'O';
            io_buf[1] = 'K';
            io_buf[2] = 10;
            usb_send(io_buf, 14);
            return 1;
        case 0x53: /* bring-up pin drive: pin, mode (0 = input float, 1 = out low, 2 = out high,
                      * 0xFF = back to the LED cycle). Only the LED pins and GPIO15. */
            if (plen != 2) {
                reply_fail(0x0102);
                return 1;
            }
            if (p[1] == 0xFF) {
                led_manual = false;
                led_init();
                reply_ok();
                return 1;
            }
            if ((p[0] != 0 && p[0] != 1 && p[0] != 14 && p[0] != 15) || p[1] > 2) {
                reply_fail(0x0103);
                return 1;
            }
            led_manual = true;
            if (p[1] == 0) {
                bflb_gpio_init(led_gpio, p[0], GPIO_INPUT | GPIO_FLOAT | GPIO_SMT_EN | GPIO_DRV_0);
            } else {
                if (p[1] == 1) {
                    bflb_gpio_reset(led_gpio, p[0]);
                } else {
                    bflb_gpio_set(led_gpio, p[0]);
                }
                bflb_gpio_init(led_gpio, p[0], GPIO_OUTPUT | GPIO_FLOAT | GPIO_SMT_EN | GPIO_DRV_0);
                if (p[1] == 1) {
                    bflb_gpio_reset(led_gpio, p[0]);
                } else {
                    bflb_gpio_set(led_gpio, p[0]);
                }
            }
            reply_ok();
            return 1;
        case 0x56: { /* clock snapshot: 11 words (see tools/clk_check.py) */
            uint32_t w[11];
            uint64_t mt;
            uintptr_t irq = bflb_irq_save();
            mt = bflb_mtimer_get_time_us();
            HBN_Get_RTC_Timer_Val(&w[2], &w[3]);
            bflb_irq_restore(irq);
            w[0] = (uint32_t)mt;
            w[1] = (uint32_t)(mt >> 32);
            w[4] = *(volatile uint32_t *)0x4000F000; /* HBN_CTL */
            w[5] = *(volatile uint32_t *)0x4000F030; /* HBN_GLB (root/f32k sel) */
            w[6] = *(volatile uint32_t *)0x4000F204; /* HBN_XTAL32K */
            w[7] = *(volatile uint32_t *)0x4000F884; /* AON_XTAL_CFG (capcode) */
            w[8] = *(volatile uint32_t *)0x40000000; /* GLB_CLK_CFG0 */
            bflb_ef_ctrl_read_direct(NULL, 0x58, &w[9], 1, 1);  /* KEY_SLOT_3_W3: capcode trims */
            bflb_ef_ctrl_read_direct(NULL, 0x78, &w[10], 1, 0); /* KEY_SLOT_5_W3 */
            io_buf[0] = 'O';
            io_buf[1] = 'K';
            io_buf[2] = sizeof(w);
            io_buf[3] = 0;
            memcpy(io_buf + 4, w, sizeof(w));
            usb_send(io_buf, 4 + sizeof(w));
            return 1;
        }
        case 0x58: { /* read 1..8 words: payload = word-aligned addresses; reply OK + values */
            uint32_t n = plen / 4, v;
            if (plen == 0 || plen % 4 || n > 8) {
                reply_fail(0x0102);
                return 1;
            }
            for (uint32_t i = 0; i < n; i++) {
                memcpy(&a, p + 4 * i, 4);
                if (a & 3) {
                    reply_fail(0x0103);
                    return 1;
                }
            }
            io_buf[0] = 'O';
            io_buf[1] = 'K';
            io_buf[2] = (uint8_t)(4 * n);
            io_buf[3] = 0;
            for (uint32_t i = 0; i < n; i++) {
                memcpy(&a, p + 4 * i, 4);
                v = *(volatile uint32_t *)a;
                memcpy(io_buf + 4 + 4 * i, &v, 4);
            }
            usb_send(io_buf, 4 + 4 * n);
            return 1;
        }
        case 0x57: /* f32k test: p[0] bit0 = select XTAL32K (else RC32K), bit1 = XTAL32K powered.
                    * Always enables the HBN RTC counter so the f32k rate can be measured. */
            if (plen != 1) {
                reply_fail(0x0102);
                return 1;
            }
            if (p[0] & 2) {
                HBN_Power_On_Xtal_32K();
            }
            {
                uint32_t g = *(volatile uint32_t *)0x4000F030;
                g = (g & ~(3u << 3)) | ((p[0] & 1 ? 1u : 0u) << 3);
                *(volatile uint32_t *)0x4000F030 = g;
            }
            if (!(p[0] & 2)) {
                HBN_Power_Off_Xtal_32K();
            }
            HBN_Enable_RTC_Counter();
            reply_ok();
            return 1;
        case 0x22: /* plain reset */
            reply_ok();
            bflb_mtimer_delay_ms(20);
            GLB_SW_POR_Reset();
            return 1;
        default:
            return 0;
    }
}

static void reboot_to_usb_iap(void)
{
    *(volatile uint32_t *)0x4000F100 = 0x00425355;
    __asm volatile("fence" ::: "memory");
    GLB_SW_POR_Reset();
}

int main(void)
{
    uint8_t id[8] = { 0 };
    static const char hex[] = "0123456789ABCDEF";

    board_init();
    led_init();
    APP_MARK(1);

    bflb_efuse_get_chipid(id);
    for (int i = 0; i < 6; i++) {
        serial_string[1 + 2 * i] = hex[id[i] >> 4];
        serial_string[2 + 2 * i] = hex[id[i] & 0xf];
    }
    serial_string[13] = 0;

    usbd_desc_register(0, &cdc_descriptor);
    usbd_add_interface(0, usbd_cdc_acm_init_intf(0, &intf0));
    usbd_add_interface(0, usbd_cdc_acm_init_intf(0, &intf1));
    usbd_add_endpoint(0, &cdc_acm_out_ep);
    usbd_add_endpoint(0, &cdc_acm_in_ep);
    usbd_initialize(0, 0, usbd_event_handler);
    APP_MARK(2);

    while (1) {
        APP_MARK(3);
        led_session = false;
        if (handshake_poll(5000) != 0) {
            continue;
        }
        APP_MARK(4);
        led_session = true;
        int to_cnt = 0;
        while (to_cnt < 2) {
            uint32_t len = 0;
            uint8_t *cmd = usb_recv(&len, 8000);
            if (!cmd || !len) {
                to_cnt++;
                stat_timeouts++;
                continue;
            }
            to_cnt = 0;
            stat_cmds++;
            if (flash_cmd(cmd, len)) {
                continue;
            }
            if (cmd[0] == 0x36) {
                reply_buf[0] = 'O';
                reply_buf[1] = 'K';
                reply_buf[2] = 4;
                reply_buf[3] = 0;
                reply_buf[4] = (uint8_t)stat_cmds;
                reply_buf[5] = (uint8_t)(stat_cmds >> 8);
                reply_buf[6] = (uint8_t)len;
                reply_buf[7] = (uint8_t)(len >> 8);
                usb_send(reply_buf, 8);
            } else {
                reply_buf[0] = 'O';
                reply_buf[1] = 'K';
                usb_send(reply_buf, 2);
                if (cmd[0] == 0x21) {
                    bflb_mtimer_delay_ms(20);
                    reboot_to_usb_iap();
                }
            }
        }
    }
}
