/*
 * USB for the BL702 port (CherryUSB, full speed):
 *   - CDC ACM console: printk/LOG output (zc_console_write) and the Zephyr UART irq API the
 *     fork's console.c uses;
 *   - optional HID interface implementing Zephyr's usbd_hid device API (hid_device_register /
 *     hid_device_submit_report / hid_device_ops) for the fork's receiver hid.c;
 *   - Zephyr device_next usbd_* entry points for the fork's usb.c (which owns the receiver usb.h
 *     API and the serial/console lifecycle); bus events become USBD_MSG_* delivered in task context;
 *   - Bouffalo "BOUFFALOLAB5555RESET" on the CDC port reboots into boot2's UF2 drive (explicit entry);
 *   - the SW0 double tap right after the host configures USB does the same (zc_uf2_button_group).
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include <zephyr/kernel.h>
#include <zephyr/drivers/uart.h>
#include <zephyr/usb/class/usbd_hid.h>
/* Zephyr and CherryUSB both define struct usb_device_descriptor; only the Zephyr API types are used here */
#define usb_device_descriptor zc_usb_device_descriptor
#include <zephyr/usb/usbd.h>
#undef usb_device_descriptor

#include "usbd_core.h"
#include "usbd_cdc_acm.h"
#include "usbd_hid.h"

#include "bflb_efuse.h"
#include "bl702_glb.h"
#include "zc_uf2_entry.h"
#include "zc_usb_control.h"
#include "zc_ram_image.h"
#include "zc_serial.h"
#ifdef ZC_ROLE_RECEIVER
#include "esb_ota.h"
#endif
#ifdef ZC_BOARD_PCB2
#include "pcb2_fem.h"
static volatile bool usb_suspended;
#endif

#define CDC_IN_EP 0x81
#define CDC_OUT_EP 0x02
#define CDC_INT_EP 0x83
#define HID_IN_EP 0x84
#define HID_OUT_EP 0x05
#define EP_MPS 64

#ifndef CONFIG_DANGOFBT_USB_DEVICE_VID
#define CONFIG_DANGOFBT_USB_DEVICE_VID 0x1209
#endif
#ifndef CONFIG_DANGOFBT_USB_DEVICE_PID
#define CONFIG_DANGOFBT_USB_DEVICE_PID 0x7690
#endif
#ifndef CONFIG_DANGOFBT_USB_DEVICE_MANUFACTURER
#define CONFIG_DANGOFBT_USB_DEVICE_MANUFACTURER "DangoFBT"
#endif
#ifndef CONFIG_DANGOFBT_USB_DEVICE_PRODUCT
#define CONFIG_DANGOFBT_USB_DEVICE_PRODUCT "DangoFBT BL702"
#endif
#ifndef CONFIG_DANGOFBT_USB_DEVICE_MAX_POWER
#define CONFIG_DANGOFBT_USB_DEVICE_MAX_POWER 100
#endif

/* devices the fork code gets with DEVICE_DT_GET */
const struct device __zc_dev_DT_N_CHOSEN_zephyr_console = { .name = "cdc_acm", .ready = true };
const struct device __zc_dev_DT_N_NODELABEL_hid_dev_0 = { .name = "hid_dev_0", .ready = true };
const struct device __zc_dev_DT_N_NODELABEL_zephyr_udc0 = { .name = "udc0", .ready = true };

/* ------------------------------------------------------------------ descriptors */
static char serial_string[20];
static uint8_t device_descriptor[18];
#ifdef ZC_ROLE_RECEIVER
/* EP5 is either CDC notification IN or the RAM updater's HID OUT.
 * HID SET_REPORT still uses EP0 in the normal two-console layout. */
#define HID_DESC_SIZE (9 + 9 + 7 + CDC_ACM_DESCRIPTOR_LEN)
#define REMOTE_INT_EP 0x85
#define REMOTE_OUT_EP 0x06
#define REMOTE_IN_EP 0x87
static volatile bool ota_mode;
static volatile uint8_t remote_staged;
static void remote_service(void);
static void remote_reset(void);
#else
#define HID_DESC_SIZE 0
#endif
static uint8_t config_descriptor[9 + CDC_ACM_DESCRIPTOR_LEN + HID_DESC_SIZE];
static const uint8_t device_quality_descriptor[] = {
    0x0a, USB_DESCRIPTOR_TYPE_DEVICE_QUALIFIER, 0x00, 0x02, 0x00, 0x00, 0x00, 0x40, 0x00, 0x00,
};
static const char langid[] = { 0x09, 0x04 };

static const struct device *hid_dev;
static const struct hid_device_ops *hid_ops;
static const uint8_t *hid_report_desc;
static uint16_t hid_report_desc_len;

static const uint8_t *device_descriptor_callback(uint8_t speed)
{
    (void)speed;
    return device_descriptor;
}

static const uint8_t *config_descriptor_callback(uint8_t speed)
{
    (void)speed;
    return config_descriptor;
}

static const uint8_t *device_quality_descriptor_callback(uint8_t speed)
{
    (void)speed;
    return device_quality_descriptor;
}

static const char *string_descriptor_callback(uint8_t speed, uint8_t index)
{
    (void)speed;
    switch (index) {
    case 0:
        return langid;
    case 1:
        return CONFIG_DANGOFBT_USB_DEVICE_MANUFACTURER;
    case 2:
        return CONFIG_DANGOFBT_USB_DEVICE_PRODUCT;
    case 3:
        return serial_string;
#ifdef ZC_ROLE_RECEIVER
    case 4:
        return "Tracker Console";
#endif
    default:
        return NULL;
    }
}

static const struct usb_descriptor zc_descriptor = {
    .device_descriptor_callback = device_descriptor_callback,
    .config_descriptor_callback = config_descriptor_callback,
    .device_quality_descriptor_callback = device_quality_descriptor_callback,
    .string_descriptor_callback = string_descriptor_callback,
};

static void build_descriptors(void)
{
    const uint8_t dev[] = { USB_DEVICE_DESCRIPTOR_INIT(USB_2_0, 0xEF, 0x02, 0x01, CONFIG_DANGOFBT_USB_DEVICE_VID,
                                                       CONFIG_DANGOFBT_USB_DEVICE_PID, 0x0100, 0x01) };
    memcpy(device_descriptor, dev, sizeof(dev));

    uint8_t *p = config_descriptor;
    uint16_t total = 9 + CDC_ACM_DESCRIPTOR_LEN;
    uint8_t interfaces = 2;
#ifdef ZC_ROLE_RECEIVER
    if (hid_ops) {
        total += ota_mode ? 9 + 9 + 7 + 7 : HID_DESC_SIZE;
        interfaces = ota_mode ? 3 : 5;
    }
#endif
    const uint8_t cfg[] = { USB_CONFIG_DESCRIPTOR_INIT(total, interfaces, 0x01, USB_CONFIG_BUS_POWERED,
                                                       CONFIG_DANGOFBT_USB_DEVICE_MAX_POWER) };
    memcpy(p, cfg, sizeof(cfg));
    p += sizeof(cfg);
    const uint8_t cdc[] = { CDC_ACM_DESCRIPTOR_INIT(0x00, CDC_INT_EP, CDC_OUT_EP, CDC_IN_EP, EP_MPS, 0x02) };
    memcpy(p, cdc, sizeof(cdc));
    p += sizeof(cdc);
#ifdef ZC_ROLE_RECEIVER
    if (hid_ops) {
        /* Interface 2: HID, no boot subclass, report descriptor from the fork's hid.c, 1 ms interrupt EPs */
        const uint8_t hid[] = {
            0x09, USB_DESCRIPTOR_TYPE_INTERFACE, 0x02, 0x00, ota_mode ? 2 : 1, 0x03, 0x00, 0x00, 0x00,
            0x09, HID_DESCRIPTOR_TYPE_HID, 0x11, 0x01, 0x00, 0x01, HID_DESCRIPTOR_TYPE_HID_REPORT,
            (uint8_t)(hid_report_desc_len & 0xff), (uint8_t)(hid_report_desc_len >> 8),
            0x07, USB_DESCRIPTOR_TYPE_ENDPOINT, HID_IN_EP, 0x03, EP_MPS, 0x00, 0x01,
            0x07, USB_DESCRIPTOR_TYPE_ENDPOINT, HID_OUT_EP, 0x03, EP_MPS, 0x00, 0x01,
        };
        memcpy(p, hid, ota_mode ? sizeof(hid) : sizeof(hid)-7);
        if (!ota_mode) {
            const uint8_t remote[] = {
                CDC_ACM_DESCRIPTOR_INIT(3, REMOTE_INT_EP, REMOTE_OUT_EP, REMOTE_IN_EP, EP_MPS, 4)
            };
            memcpy(p + sizeof(hid)-7, remote, sizeof(remote));
        }
    }
#endif
}

/* ------------------------------------------------------------------ state */
static volatile bool usb_configured; /* bus state, gates endpoint writes */
static volatile bool usb_dtr;
/* Last USBD_MSG_CONFIGURATION in k_uptime ms, -1 while unconfigured. */
static volatile int64_t usb_configured_ms = -1;

/* USBD_MSG_* queue: filled from the USB ISR, drained by the cdc task (Zephyr delivers usbd
 * messages from a thread too, and the fork's callback takes mutexes). */
static struct usbd_context *usbd_ctx;
#define MSGQ_LEN 8
static struct usbd_msg msgq[MSGQ_LEN];
static volatile uint8_t msgq_head, msgq_tail;
static void cdc_kick(void);

static void usbd_post_dev(enum usbd_msg_type type, int status, const struct device *dev)
{
    uint8_t next = (msgq_head + 1) % MSGQ_LEN;
    if (next == msgq_tail) {
        return;
    }
    msgq[msgq_head] = (struct usbd_msg){ .type = type, .status = status, .dev = dev };
    msgq_head = next;
    cdc_kick();
}

static void usbd_post(enum usbd_msg_type type, int status)
{
    usbd_post_dev(type, status, NULL);
}

static bool usbd_dispatch(void)
{
    bool delivered = false;
    while (msgq_tail != msgq_head) {
        delivered = true;
        struct usbd_msg m = msgq[msgq_tail];
        msgq_tail = (msgq_tail + 1) % MSGQ_LEN;
        if (m.type == USBD_MSG_CONFIGURATION && m.status) {
            usb_configured_ms = k_uptime_get();
        } else if (m.type == USBD_MSG_RESET || m.type == USBD_MSG_CONFIGURATION) {
            usb_configured_ms = -1;
        }
        /* class-level readiness first (Zephyr: class enable/disable precede the app message) */
        if (hid_ops && hid_ops->iface_ready && (m.type == USBD_MSG_RESET || m.type == USBD_MSG_CONFIGURATION)) {
            hid_ops->iface_ready(hid_dev, m.type == USBD_MSG_CONFIGURATION && m.status);
        }
        if (usbd_ctx && usbd_ctx->msg_cb) {
            usbd_ctx->msg_cb(usbd_ctx, &m);
        }
    }
    return delivered;
}

/* ------------------------------------------------------------------ CDC console */
static USB_NOCACHE_RAM_SECTION USB_MEM_ALIGNX uint8_t cdc_rx_buf[EP_MPS];
static USB_NOCACHE_RAM_SECTION USB_MEM_ALIGNX uint8_t cdc_tx_buf[256];
static volatile bool cdc_tx_busy;

#define TXR_SIZE 2048
static uint8_t txr[TXR_SIZE];
static volatile uint32_t txr_head, txr_tail; /* head: write, tail: read */
#define RXR_SIZE 256
static uint8_t rxr[RXR_SIZE];
static volatile uint32_t rxr_head, rxr_tail;

static TaskHandle_t cdc_task_handle;
static uart_irq_callback_user_data_t uart_cb;
static void *uart_cb_data;
static volatile bool uart_tx_irq_en, uart_rx_irq_en;

#ifdef ZC_ROLE_TRACKER
/* The wired recovery console and the attached terminal are mutually
 * exclusive. Share the output ring and line buffer. Wired DTR wins. */
static struct zc_serial_input input;
static uint32_t remote_seen;
static uint16_t delivered, sent;
static bool wired_overflow, last_cr, output_lost;

static void reset_terminal(uint8_t session)
{
    input.session = session;
    input.index = input.used = 0;
    delivered = sent = 0;
    output_lost = wired_overflow = last_cr = false;
    txr_tail = txr_head;
    rxr_tail = rxr_head;
    zc_console_new_session();
}

bool zc_serial_active(void) { return input.session != 0; }

void zc_serial_disconnect(void)
{
    unsigned key = irq_lock();
    if (input.session) reset_terminal(0);
    irq_unlock(key);
}

void zc_serial_ping(uint8_t epoch, uint8_t ping[4])
{
    unsigned key = irq_lock();
    if (!usb_dtr) {
        ping[0] = ZC_SERIAL_MAGIC;
        ping[1] = epoch;
        ping[2] = input.session;
        ping[3] = input.index;
    }
    irq_unlock(key);
}

void zc_serial_pong(const uint8_t pong[4])
{
    unsigned key = irq_lock();
    if (!usb_dtr && pong[0]) {
        if (pong[1] == ZC_SERIAL_OPEN && pong[0] != input.session) reset_terminal(pong[0]);
        if (pong[0] == input.session) {
            remote_seen = k_uptime_get_32();
            if (pong[1] == ZC_SERIAL_ACK) {
                uint16_t advance = zc_le16(pong+2) - delivered;
                if (advance <= sent) {
                    txr_tail = (txr_tail + advance) % TXR_SIZE;
                    delivered += advance;
                    sent = 0; /* retransmit from first missing output byte */
                }
            } else {
                zc_serial_input_pair(&input, pong, zc_console_enqueue);
            }
        }
    }
    irq_unlock(key);
}

bool zc_serial_pending(void)
{
    return input.session && (txr_tail + sent) % TXR_SIZE != txr_head;
}

bool zc_serial_record(uint8_t record[ZC_SERIAL_RECORD])
{
    unsigned key = irq_lock();
    bool ready = zc_serial_pending();
    if (ready) {
        record[0] = input.session;
        zc_put16(record+1, delivered + sent);
        unsigned start = txr_tail + sent;
        unsigned n = (txr_head + 2*TXR_SIZE - start) % TXR_SIZE;
        record[3] = n < ZC_SERIAL_BYTES ? n : ZC_SERIAL_BYTES;
        for (unsigned i = 0; i < record[3]; ++i) record[4+i] = txr[(start+i) % TXR_SIZE];
    }
    irq_unlock(key);
    return ready;
}

void zc_serial_sent(const uint8_t record[ZC_SERIAL_RECORD])
{
    unsigned key = irq_lock();
    if (record[0] == input.session && zc_le16(record+1) == (uint16_t)(delivered + sent)) sent += record[3];
    irq_unlock(key);
}

static void tracker_terminal_service(void)
{
    unsigned key = irq_lock();
    if (input.session && k_uptime_get_32() - remote_seen > ZC_SERIAL_TIMEOUT) reset_terminal(0);
    if (input.session && output_lost && (txr_tail + TXR_SIZE - txr_head - 1) % TXR_SIZE > 40) {
        output_lost = false;
        printk("\n[console output truncated]\n");
    }
    irq_unlock(key);
    while (usb_dtr && rxr_head != rxr_tail) {
        key = irq_lock();
        if (!usb_dtr || rxr_head == rxr_tail) {
            irq_unlock(key);
            break;
        }
        uint8_t c = rxr[rxr_tail];
        rxr_tail = (rxr_tail + 1) % RXR_SIZE;
        if (c == '\r' || c == '\n') {
            if (!(last_cr && c == '\n')) {
                input.line[input.used] = 0;
                if (wired_overflow || !zc_console_enqueue(input.line)) {
                    zc_console_new_session();
                    printk("Line discarded\n");
                }
                wired_overflow = false;
                input.used = 0;
            }
        } else if (c == 127 || c == 8) {
            if (input.used) --input.used;
        } else if (c < 32 || c > 126 || input.used >= sizeof(input.line)-1) {
            wired_overflow = true;
        } else input.line[input.used++] = c;
        last_cr = c == '\r';
        irq_unlock(key);
    }
}
#endif

static void cdc_kick(void)
{
    zc_notify_give(cdc_task_handle); /* printk may run under irq_lock */
}

void zc_console_write(const char *buf, size_t len)
{
    unsigned int key = irq_lock();
    for (size_t i = 0; i < len; i++) {
        uint32_t next = (txr_head + 1) % TXR_SIZE;
        if (next == txr_tail) {
#ifdef ZC_ROLE_TRACKER
            output_lost = true;
#endif
            break; /* full: drop (never block a radio/sensor thread on the console) */
        }
        txr[txr_head] = (uint8_t)buf[i];
        txr_head = next;
    }
    irq_unlock(key);
    cdc_kick();
}

static uint32_t txr_free(void)
{
    return (txr_tail + TXR_SIZE - txr_head - 1) % TXR_SIZE;
}

static void cdc_try_send(void)
{
    if (!usb_configured || cdc_tx_busy) {
        return;
    }
    if (!usb_dtr) {
#ifdef ZC_ROLE_TRACKER
        if (input.session) return;
#endif
        /* nobody listening: discard old output so a later reader sees recent lines */
        if (txr_free() < TXR_SIZE / 4) {
            txr_tail = (txr_tail + TXR_SIZE / 2) % TXR_SIZE;
        }
        return;
    }
    unsigned int key = irq_lock();
    uint32_t n = 0;
    while (txr_tail != txr_head && n < sizeof(cdc_tx_buf)) {
        cdc_tx_buf[n++] = txr[txr_tail];
        txr_tail = (txr_tail + 1) % TXR_SIZE;
    }
    irq_unlock(key);
    if (n) {
        cdc_tx_busy = true;
        if (usbd_ep_start_write(0, CDC_IN_EP, cdc_tx_buf, n) != 0) {
            cdc_tx_busy = false;
        }
    }
}

static const char iap_magic[] = "BOUFFALOLAB5555RESET";
static uint8_t iap_match;
static volatile bool iap_requested;
#if ZC_DIAGNOSTICS
/* port diagnostics: "ZCSTACKS" prints per-task stack high-water marks and heap state */
static const char stk_magic[] = "ZCSTACKS";
static uint8_t stk_match;
static volatile bool stk_requested;
#ifdef ZC_BOARD_BL702S
/* low-battery off from the console (zc_main.c): "ZCLBTEST" ends by itself after 25 s, "ZCLBOFF" when the charger
 * is seen */
static const char lbt_magic[] = "ZCLBTEST", lbo_magic[] = "ZCLBOFF";
static uint8_t lbt_match, lbo_match;
static volatile bool lbt_requested, lbo_requested;
extern void zc_lowbatt_test(bool timed);
#endif

#endif
static void magic_feed(const char *magic, size_t len, uint8_t *match, volatile bool *hit, uint8_t c)
{
    if (c == (uint8_t)magic[*match]) {
        if (++*match == len) {
            *hit = true;
            *match = 0;
        }
    } else {
        *match = (c == (uint8_t)magic[0]) ? 1 : 0;
    }
}

#if ZC_DIAGNOSTICS
/* The dump is longer than the console ring and runs in the task that empties it: send what is queued. */
static void dump_flush(void)
{
    for (int i = 0; i < 200 && (txr_tail != txr_head || cdc_tx_busy); i++) {
        cdc_try_send();
        k_msleep(1);
    }
}

static volatile uint32_t hid_out_count, hid_set_report_count;
static uint32_t zc_usb_host_gaps, zc_usb_host_gap_ms; /* times the host went away, and for how long last */
static void dump_stacks(void)
{
    extern void zc_led_dump(void) __attribute__((weak));
    if (zc_led_dump) {
        zc_led_dump(); /* first: it reports the shared radio clock at the moment the request arrived */
    }
#ifdef ZC_BOARD_BL702S
    extern void zc_battery_dump(void);
    zc_battery_dump();
    extern void zc_brownout_dump(void);
    zc_brownout_dump();
    extern void zc_lowbatt_dump(void);
    zc_lowbatt_dump();
#endif
    UBaseType_t cap = uxTaskGetNumberOfTasks() + 2;
    TaskStatus_t *st = malloc(cap * sizeof(*st));
    if (!st) {
        printk("ZCSTACKS: no heap\n");
        return;
    }
    UBaseType_t n = uxTaskGetSystemState(st, cap, NULL);
    /* CPU share per task since the previous dump (run-time counter in us; ISR time lands on the
     * interrupted task and is also summed separately) */
    static uint32_t last_rt[24], last_total, last_isr;
    static TaskHandle_t last_h[24];
    extern volatile uint32_t zc_isr_us;
    uint32_t total = (uint32_t)bflb_mtimer_get_time_us(), isr = zc_isr_us;
    uint32_t span = total - last_total;
    printk("ZCSTACKS %u tasks, %u ms since last dump, ISR %u.%u%%\n", (unsigned)n, (unsigned)(span / 1000u),
           (unsigned)((uint64_t)(isr - last_isr) * 100u / (span ? span : 1)),
           (unsigned)((uint64_t)(isr - last_isr) * 1000u / (span ? span : 1) % 10u));
    for (UBaseType_t i = 0; i < n; i++) {
        uint32_t prev = 0;
        for (int k = 0; k < 24; k++) {
            if (last_h[k] == st[i].xHandle) {
                prev = last_rt[k];
            }
        }
        uint32_t d = st[i].ulRunTimeCounter - prev;
        printk("  %-16s prio %2u free %5u B cpu %3u.%u%%\n", st[i].pcTaskName, (unsigned)st[i].uxCurrentPriority,
               (unsigned)(st[i].usStackHighWaterMark * sizeof(StackType_t)),
               (unsigned)((uint64_t)d * 100u / (span ? span : 1)), (unsigned)((uint64_t)d * 1000u / (span ? span : 1) % 10u));
    }
    for (UBaseType_t i = 0; i < n && i < 24; i++) {
        last_h[i] = st[i].xHandle;
        last_rt[i] = st[i].ulRunTimeCounter;
    }
    last_total = total;
    last_isr = isr;
    free(st);
    dump_flush();
    extern char __HeapBase[], __HeapLimit[];
    printk("  heap region %u B\n", (unsigned)(__HeapLimit - __HeapBase));
#define ZC_REG(a) (*(volatile uint32_t *)(a))
    printk("  gpio psram_io %08x cfg12 %08x cfg16 %08x cfg17 %08x out %08x oe %08x\n", (unsigned)ZC_REG(0x40000088),
           (unsigned)ZC_REG(0x40000130), (unsigned)ZC_REG(0x40000140), (unsigned)ZC_REG(0x40000144),
           (unsigned)ZC_REG(0x40000188), (unsigned)ZC_REG(0x40000190));
    extern volatile uint32_t usb_v1_ep0_stat[5];
    extern volatile uint32_t usb_v1_ep_stat[4];
    printk("  usb ep0 still armed at setup %u out %u | bad setup %u, out not ours %u | bus resets %u\n",
           (unsigned)usb_v1_ep0_stat[0], (unsigned)usb_v1_ep0_stat[1], (unsigned)usb_v1_ep0_stat[2],
           (unsigned)usb_v1_ep0_stat[4], (unsigned)usb_v1_ep0_stat[3]);
    printk("  usb err %02x | stall set %u clr %u qry %u | out_nak %u | hid out %u set_rep %u\n",
           (unsigned)(ZC_REG(0x4000D81C) & 0xffu), (unsigned)usb_v1_ep_stat[0], (unsigned)usb_v1_ep_stat[1],
           (unsigned)usb_v1_ep_stat[2], (unsigned)usb_v1_ep_stat[3], (unsigned)hid_out_count,
           (unsigned)hid_set_report_count);
    if (hid_ops) {
        printk("  usb ep4 cfg %08x fifo %08x | ep5 cfg %08x fifo %08x\n", (unsigned)ZC_REG(0x4000D84C),
               (unsigned)ZC_REG(0x4000D944), (unsigned)ZC_REG(0x4000D850), (unsigned)ZC_REG(0x4000D954));
    }
    printk("  usb frame %u host %u away %u times, last %u ms | xcvr %08x\n", (unsigned)(ZC_REG(0x4000D818) & 0x7ffu),
           (unsigned)zc_usb_host_present(), (unsigned)zc_usb_host_gaps, (unsigned)zc_usb_host_gap_ms,
           (unsigned)ZC_REG(0x40000228));
    dump_flush();
    extern void esb_bl702_dump(void);
    esb_bl702_dump();
    dump_flush();
    extern uint32_t zc_tp_cyc[12] __attribute__((weak)), zc_tp_n[12] __attribute__((weak));
    if (zc_tp_cyc) {
        for (int i = 0; i < 12; i++) {
            printk("  tp%d n %u cyc/call %u\n", i, (unsigned)zc_tp_n[i], zc_tp_n[i] ? (unsigned)(zc_tp_cyc[i] / zc_tp_n[i]) : 0u);
            zc_tp_cyc[i] = zc_tp_n[i] = 0;
        }
    }
    dump_flush();
    extern void zc_esb_conn_dump(void) __attribute__((weak));
    if (zc_esb_conn_dump) {
        zc_esb_conn_dump();
    }
    extern void zc_i2c_dump(void) __attribute__((weak));
    if (zc_i2c_dump) {
        zc_i2c_dump();
    }
    extern void zc_qmi_dump(void) __attribute__((weak));
    if (zc_qmi_dump) {
        zc_qmi_dump();
    }
    extern volatile uint32_t zc_heartbeat_ticks __attribute__((weak));
    printk("  heartbeat ticks %u\n", &zc_heartbeat_ticks ? (unsigned)zc_heartbeat_ticks : 0u);
}

#endif
/* HBN_RSV0 survives the software reset; boot2 reads and clears it (zc_uf2_entry.h). */
void zc_reboot_to_boot2(uint32_t flag)
{
    *(volatile uint32_t *)0x4000F100 = flag;
    __asm volatile("fence" ::: "memory");
    zc_boot_strap_wait_release();
    GLB_SW_POR_Reset();
}

void zc_uf2_button_group(int presses, int64_t first_ms, int64_t last_ms)
{
    unsigned key = irq_lock();
    bool enter = usb_configured && zc_uf2_tap_qualifies(usb_configured_ms, presses, first_ms, last_ms);
    irq_unlock(key);
    if (enter) {
        printk("SW0 double tap after USB attach: rebooting into the boot2 UF2 drive\n");
        zc_reboot_to_boot2(ZC_BOOT2_UF2);
    }
}

static void cdc_bulk_out(uint8_t busid, uint8_t ep, uint32_t nbytes)
{
    (void)ep;
    for (uint32_t i = 0; i < nbytes; i++) {
        uint8_t c = cdc_rx_buf[i];
        magic_feed(iap_magic, sizeof(iap_magic) - 1, &iap_match, &iap_requested, c);
#if ZC_DIAGNOSTICS
        magic_feed(stk_magic, sizeof(stk_magic) - 1, &stk_match, &stk_requested, c);
#ifdef ZC_BOARD_BL702S
        magic_feed(lbt_magic, sizeof(lbt_magic) - 1, &lbt_match, &lbt_requested, c);
        magic_feed(lbo_magic, sizeof(lbo_magic) - 1, &lbo_match, &lbo_requested, c);
#endif
#endif
        uint32_t next = (rxr_head + 1) % RXR_SIZE;
        if (next != rxr_tail) {
            rxr[rxr_head] = c;
            rxr_head = next;
#ifdef ZC_ROLE_TRACKER
        } else {
            wired_overflow = true;
#endif
        }
    }
    usbd_ep_start_read(busid, CDC_OUT_EP, cdc_rx_buf, sizeof(cdc_rx_buf));
    cdc_kick();
}

static void cdc_bulk_in(uint8_t busid, uint8_t ep, uint32_t nbytes)
{
    (void)ep;
    if ((nbytes % EP_MPS) == 0 && nbytes) {
        usbd_ep_start_write(busid, CDC_IN_EP, NULL, 0);
    } else {
        cdc_tx_busy = false;
        cdc_kick();
    }
}

void usbd_cdc_acm_set_dtr(uint8_t busid, uint8_t intf, bool dtr)
{
    (void)busid;
#ifdef ZC_ROLE_RECEIVER
    if (intf == 3 && !ota_mode) {
        if (!dtr) remote_staged = 0;
        zc_serial_dtr(dtr);
        cdc_kick();
        return;
    }
#endif
    if (intf != 0) return;
#ifdef ZC_ROLE_TRACKER
    if (usb_dtr != dtr && (dtr || !input.session)) reset_terminal(0);
#endif
    usb_dtr = dtr;
    usbd_post_dev(USBD_MSG_CDC_ACM_CONTROL_LINE_STATE, dtr, &__zc_dev_DT_N_CHOSEN_zephyr_console);
    cdc_kick();
}

extern void zc_boot_guard_feed(bool usb_configured);

static void cdc_task(void *arg)
{
    (void)arg;
    /* Preserve the startup delay while drivers, radio and HID initialize.
     * The same task owns USB setup, message dispatch and DTR transitions. */
    vTaskDelay(pdMS_TO_TICKS(500));
    zc_usb_control_start();
    TickType_t last_control = xTaskGetTickCount();
    bool seen_dtr = false;
    for (;;) {
        ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(20));
        zc_boot_guard_feed(usb_configured);
#ifdef ZC_BOARD_PCB2
        /* USB v1 does not always report suspend. Use the SOF watchdog too. */
        pcb2_fem_usb(usb_configured && !usb_suspended && zc_usb_host_present());
#endif
        if (iap_requested) {
            vTaskDelay(pdMS_TO_TICKS(50));
            zc_reboot_to_boot2(ZC_BOOT2_UF2);
        }
        bool delivered = usbd_dispatch();
        TickType_t now = xTaskGetTickCount();
        if (delivered || usb_dtr != seen_dtr || now - last_control >= pdMS_TO_TICKS(1000)) {
            seen_dtr = usb_dtr;
            last_control = now;
            zc_usb_control_step();
        }
#if ZC_DIAGNOSTICS
        if (stk_requested) {
            stk_requested = false;
            dump_stacks();
        }
#ifdef ZC_BOARD_BL702S
        if (lbt_requested || lbo_requested) {
            zc_lowbatt_test(lbt_requested);
            lbt_requested = lbo_requested = false;
        }
#endif
#endif
#ifdef ZC_ROLE_RECEIVER
        remote_service();
#else
        tracker_terminal_service();
#endif
        cdc_try_send();
        /* emulate the UART irq for the console: call while RX data is waiting or TX irq is enabled */
        for (int guard = 0; guard < 8 && uart_cb; guard++) {
            bool rx = uart_rx_irq_en && rxr_head != rxr_tail;
            bool tx = uart_tx_irq_en && txr_free() > 64;
            if (!rx && !tx) {
                break;
            }
            uart_cb(&__zc_dev_DT_N_CHOSEN_zephyr_console, uart_cb_data);
        }
    }
}

/* Zephyr UART API on the CDC console */
int uart_poll_in(const struct device *dev, unsigned char *c)
{
    (void)dev;
    if (rxr_head == rxr_tail) {
        return -1;
    }
    *c = rxr[rxr_tail];
    rxr_tail = (rxr_tail + 1) % RXR_SIZE;
    return 0;
}

void uart_poll_out(const struct device *dev, unsigned char c)
{
    (void)dev;
    zc_console_write((const char *)&c, 1);
}

int uart_fifo_fill(const struct device *dev, const uint8_t *tx_data, int size)
{
    (void)dev;
    int n = (int)txr_free();
    if (n > size) {
        n = size;
    }
    zc_console_write((const char *)tx_data, (size_t)n);
    return n;
}

int uart_fifo_read(const struct device *dev, uint8_t *rx_data, const int size)
{
    int n = 0;
    while (n < size && uart_poll_in(dev, &rx_data[n]) == 0) {
        n++;
    }
    return n;
}

void uart_irq_tx_enable(const struct device *dev)
{
    (void)dev;
    uart_tx_irq_en = true;
    cdc_kick();
}

void uart_irq_tx_disable(const struct device *dev)
{
    (void)dev;
    uart_tx_irq_en = false;
}

int uart_irq_tx_ready(const struct device *dev)
{
    (void)dev;
    return uart_tx_irq_en && txr_free() > 64;
}

int uart_irq_tx_complete(const struct device *dev)
{
    (void)dev;
    return txr_head == txr_tail && !cdc_tx_busy;
}

void uart_irq_rx_enable(const struct device *dev)
{
    (void)dev;
    uart_rx_irq_en = true;
    cdc_kick();
}

void uart_irq_rx_disable(const struct device *dev)
{
    (void)dev;
    uart_rx_irq_en = false;
}

int uart_irq_rx_ready(const struct device *dev)
{
    (void)dev;
    return rxr_head != rxr_tail;
}

int uart_irq_is_pending(const struct device *dev)
{
    return (uart_rx_irq_en && uart_irq_rx_ready(dev)) || uart_irq_tx_ready(dev);
}

int uart_irq_update(const struct device *dev)
{
    (void)dev;
    return 1;
}

int uart_irq_callback_user_data_set(const struct device *dev, uart_irq_callback_user_data_t cb, void *user_data)
{
    (void)dev;
    uart_cb = cb;
    uart_cb_data = user_data;
    return 0;
}

int uart_line_ctrl_get(const struct device *dev, uint32_t ctrl, uint32_t *val)
{
    (void)dev;
    if (ctrl == UART_LINE_CTRL_DTR) {
        *val = usb_dtr;
        return 0;
    }
    if (ctrl == UART_LINE_CTRL_BAUD_RATE) {
        *val = 115200;
        return 0;
    }
    return -ENOTSUP;
}

#ifdef ZC_ROLE_RECEIVER
/* ------------------------------------------------------------------ HID (Zephyr usbd_hid API) */
static USB_NOCACHE_RAM_SECTION USB_MEM_ALIGNX uint8_t hid_out_buf[EP_MPS];
static USB_NOCACHE_RAM_SECTION USB_MEM_ALIGNX uint8_t hid_in_buf[EP_MPS];
static USB_NOCACHE_RAM_SECTION USB_MEM_ALIGNX uint8_t hid_ctrl_buf[EP_MPS];
static volatile bool hid_in_busy;
static const uint8_t *hid_in_report;
static uint32_t hid_idle_ms;

int hid_device_register(const struct device *dev, const uint8_t *const rdesc, const uint16_t rsize,
                        const struct hid_device_ops *const ops)
{
    hid_dev = dev;
    hid_report_desc = rdesc;
    hid_report_desc_len = rsize;
    hid_ops = ops;
    return 0;
}

int hid_device_submit_report(const struct device *dev, const uint16_t size, const uint8_t *const report)
{
    (void)dev;
    if (!usb_configured) {
        return -EACCES;
    }
    if (size > EP_MPS) {
        return -ENOSPC;
    }
    unsigned int key = irq_lock();
    if (hid_in_busy) {
        irq_unlock(key);
        return -EBUSY;
    }
    hid_in_busy = true;
    irq_unlock(key);
    memcpy(hid_in_buf, report, size);
    hid_in_report = report;
    if (usbd_ep_start_write(0, HID_IN_EP, hid_in_buf, size) != 0) {
        hid_in_busy = false;
        return -EIO;
    }
    return 0;
}

static void hid_int_in(uint8_t busid, uint8_t ep, uint32_t nbytes)
{
    (void)busid;
    (void)ep;
    (void)nbytes;
    hid_in_busy = false;
    if (hid_ops && hid_ops->input_report_done) {
        hid_ops->input_report_done(hid_dev, hid_in_report);
    }
}

static void hid_int_out(uint8_t busid, uint8_t ep, uint32_t nbytes)
{
    uint8_t report[EP_MPS];
    uint16_t len = nbytes > EP_MPS ? EP_MPS : (uint16_t)nbytes;

    (void)ep;
#if ZC_DIAGNOSTICS
    hid_out_count++;
#endif
    memcpy(report, hid_out_buf, len);
    /* Re-arm EP5 before running the HID callback (OTA DATA computes CRC32 inline) so the endpoint minimizes NAK time. */
    usbd_ep_start_read(busid, HID_OUT_EP, hid_out_buf, sizeof(hid_out_buf));
    if (hid_ops && hid_ops->output_report) {
        hid_ops->output_report(hid_dev, len, report);
    }
}

void usbd_hid_get_report(uint8_t busid, uint8_t intf, uint8_t report_id, uint8_t report_type, uint8_t **data,
                         uint32_t *len)
{
    (void)busid;
    (void)intf;
    int r = -ENOTSUP;
    if (hid_ops && hid_ops->get_report) {
        r = hid_ops->get_report(hid_dev, report_type, report_id, sizeof(hid_ctrl_buf), hid_ctrl_buf);
    }
    *data = hid_ctrl_buf;
    *len = r > 0 ? (uint32_t)r : 0;
}

void usbd_hid_set_report(uint8_t busid, uint8_t intf, uint8_t report_id, uint8_t report_type, uint8_t *report,
                         uint32_t report_len)
{
    (void)busid;
    (void)intf;
#if ZC_DIAGNOSTICS
    hid_set_report_count++;
#endif
    if (hid_ops && hid_ops->set_report) {
        hid_ops->set_report(hid_dev, report_type, report_id, (uint16_t)report_len, report);
    }
}

void usbd_hid_set_idle(uint8_t busid, uint8_t intf, uint8_t report_id, uint8_t duration)
{
    (void)busid;
    (void)intf;
    hid_idle_ms = (uint32_t)duration * 4U;
    if (hid_ops && hid_ops->set_idle) {
        hid_ops->set_idle(hid_dev, report_id, hid_idle_ms);
    }
}

uint8_t usbd_hid_get_idle(uint8_t busid, uint8_t intf, uint8_t report_id)
{
    (void)busid;
    (void)intf;
    if (hid_ops && hid_ops->get_idle) {
        return (uint8_t)(hid_ops->get_idle(hid_dev, report_id) / 4U);
    }
    return (uint8_t)(hid_idle_ms / 4U);
}

/* Receiver self-OTA (fork receiver_ram_ota.c): what the RAM engine needs to keep serving this
 * enumerated device. The controller itself is left as configured. */
int zc_usb_ota_handoff(struct zc_ram_usb *u)
{
    uint16_t cfg_len = config_descriptor[2] | config_descriptor[3] << 8;
    if (!ota_mode || !usb_configured || !hid_ops || cfg_len > sizeof(config_descriptor) ||
        sizeof(device_descriptor) + cfg_len > sizeof(u->desc)) {
        return -1;
    }
    u->in_ep = HID_IN_EP;
    u->out_ep = HID_OUT_EP;
    u->dev_len = sizeof(device_descriptor);
    u->cfg_len = cfg_len;
    memcpy(u->desc, device_descriptor, sizeof(device_descriptor));
    memcpy(u->desc + sizeof(device_descriptor), config_descriptor, cfg_len);
    return 0;
}

#endif
#ifdef ZC_ROLE_RECEIVER
static USB_NOCACHE_RAM_SECTION USB_MEM_ALIGNX uint8_t remote_rx[EP_MPS], remote_tx[EP_MPS];
static volatile uint8_t remote_n;
static volatile bool remote_busy;

static void remote_reset(void)
{
    remote_n = remote_staged = 0;
    remote_busy = false;
    zc_serial_dtr(false);
    zc_serial_attach(-1);
}

static void remote_out(uint8_t busid, uint8_t ep, uint32_t n)
{
    if (!n) usbd_ep_start_read(busid, ep, remote_rx, sizeof(remote_rx));
    else remote_n = n;
    cdc_kick();
}

static void remote_in(uint8_t busid, uint8_t ep, uint32_t n)
{
    (void)busid;
    (void)ep;
    (void)n;
    remote_busy = false;
    cdc_kick();
}

static void remote_service(void)
{
    if (ota_mode || !usb_configured) return;
    zc_serial_tick();
    if (remote_n) {
        zc_serial_rx(remote_rx, remote_n);
        remote_n = 0;
        usbd_ep_start_read(0, REMOTE_OUT_EP, remote_rx, sizeof(remote_rx));
    }
    if (!remote_busy) {
        /* Short transfers need no terminating ZLP. */
        unsigned key = irq_lock();
        if (!remote_staged) remote_staged = zc_serial_read(remote_tx, sizeof(remote_tx)-1);
        if (remote_staged) {
            remote_busy = true;
            if (usbd_ep_start_write(0, REMOTE_IN_EP, remote_tx, remote_staged)) remote_busy = false;
            else remote_staged = 0;
        }
        irq_unlock(key);
    }
}

static struct usbd_interface remote_control, remote_data;
static struct usbd_endpoint remote_in_ep = { .ep_addr = REMOTE_IN_EP, .ep_cb = remote_in };
static struct usbd_endpoint remote_out_ep = { .ep_addr = REMOTE_OUT_EP, .ep_cb = remote_out };
#endif

/* ------------------------------------------------------------------ init */
static void usbd_event_handler(uint8_t busid, uint8_t event)
{
    switch (event) {
    case USBD_EVENT_RESET:
    case USBD_EVENT_DISCONNECTED:
        usb_configured = false;
#ifdef ZC_ROLE_TRACKER
        if (usb_dtr) reset_terminal(0);
#endif
        usb_dtr = false;
        cdc_tx_busy = false;
#ifdef ZC_ROLE_RECEIVER
        hid_in_busy = false;
        remote_reset();
#endif
        usbd_post(USBD_MSG_RESET, 0);
        break;
    case USBD_EVENT_SUSPEND:
#ifdef ZC_BOARD_PCB2
        usb_suspended = true;
#endif
        usbd_post(USBD_MSG_SUSPEND, 0);
        break;
    case USBD_EVENT_RESUME:
#ifdef ZC_BOARD_PCB2
        usb_suspended = false;
#endif
        usbd_post(USBD_MSG_RESUME, 0);
        break;
    case USBD_EVENT_CONFIGURED:
#ifdef ZC_BOARD_PCB2
        usb_suspended = false;
#endif
        usb_configured = true;
        cdc_tx_busy = false;
#ifdef ZC_ROLE_RECEIVER
        hid_in_busy = false;
#endif
        usbd_ep_start_read(busid, CDC_OUT_EP, cdc_rx_buf, sizeof(cdc_rx_buf));
#ifdef ZC_ROLE_RECEIVER
        if (hid_ops && !ota_mode) {
            usbd_ep_start_read(busid, REMOTE_OUT_EP, remote_rx, sizeof(remote_rx));
        } else if (hid_ops) {
            usbd_ep_start_read(busid, HID_OUT_EP, hid_out_buf, sizeof(hid_out_buf));
        }
#endif
        usbd_post(USBD_MSG_CONFIGURATION, 1);
        break;
    default:
        break;
    }
}

static struct usbd_endpoint cdc_out_ep = { .ep_addr = CDC_OUT_EP, .ep_cb = cdc_bulk_out };
static struct usbd_endpoint cdc_in_ep = { .ep_addr = CDC_IN_EP, .ep_cb = cdc_bulk_in };
#ifdef ZC_ROLE_RECEIVER
static struct usbd_endpoint hid_in_ep = { .ep_addr = HID_IN_EP, .ep_cb = hid_int_in };
static struct usbd_endpoint hid_out_ep = { .ep_addr = HID_OUT_EP, .ep_cb = hid_int_out };
#endif
static struct usbd_interface intf0, intf1, intf2;
static StaticTask_t cdc_task_tcb;
static StackType_t cdc_task_stack[768];

/* Start-task init: console path only (printk works before the fork's usb.c enables the bus). */
void zc_usb_init(void)
{
    uint8_t id[8];
    bflb_efuse_get_chipid(id);
    snprintf(serial_string, sizeof(serial_string), "%02X%02X%02X%02X%02X%02X", id[0], id[1], id[2], id[3], id[4], id[5]);
    cdc_task_handle = xTaskCreateStatic(cdc_task, "cdc", ARRAY_SIZE(cdc_task_stack), NULL, configMAX_PRIORITIES - 6,
                                        cdc_task_stack, &cdc_task_tcb);
}

/* ------------------------------------------------------------------ Zephyr usbd_* (device_next) */
int usbd_add_descriptor(struct usbd_context *uds_ctx, struct usbd_desc_node *dn)
{
    (void)uds_ctx;
    (void)dn; /* strings come from the same CONFIG_DANGOFBT_USB_DEVICE_* values */
    return 0;
}

int usbd_add_configuration(struct usbd_context *uds_ctx, enum usbd_speed speed, struct usbd_config_node *cd)
{
    (void)uds_ctx;
    (void)cd;
    return speed == USBD_SPEED_FS ? 0 : -ENOTSUP;
}

int usbd_register_all_classes(struct usbd_context *uds_ctx, enum usbd_speed speed, uint8_t cfg,
                              const char *const blocklist[])
{
    (void)uds_ctx;
    (void)speed;
    (void)cfg;
    (void)blocklist; /* CDC ACM + (if registered) HID */
    return 0;
}

int usbd_device_set_code_triple(struct usbd_context *uds_ctx, enum usbd_speed speed, uint8_t base_class,
                                uint8_t subclass, uint8_t protocol)
{
    (void)uds_ctx;
    (void)speed;
    (void)base_class;
    (void)subclass;
    (void)protocol; /* IAD triple EF/02/01 is what build_descriptors() emits */
    return 0;
}

int usbd_msg_register_cb(struct usbd_context *uds_ctx, usbd_msg_cb_t cb)
{
    uds_ctx->msg_cb = cb;
    return 0;
}

int usbd_init(struct usbd_context *uds_ctx)
{
    if (uds_ctx->initialized) {
        return -EALREADY;
    }
    usbd_ctx = uds_ctx;
    build_descriptors();
    usbd_desc_register(0, &zc_descriptor);
    usbd_add_interface(0, usbd_cdc_acm_init_intf(0, &intf0));
    usbd_add_interface(0, usbd_cdc_acm_init_intf(0, &intf1));
    usbd_add_endpoint(0, &cdc_out_ep);
    usbd_add_endpoint(0, &cdc_in_ep);
#ifdef ZC_ROLE_RECEIVER
    if (hid_ops) {
        usbd_add_interface(0, usbd_hid_init_intf(0, &intf2, hid_report_desc, hid_report_desc_len));
        usbd_add_endpoint(0, &hid_in_ep);
        if (ota_mode) {
            usbd_add_endpoint(0, &hid_out_ep);
        } else {
            usbd_add_interface(0, usbd_cdc_acm_init_intf(0, &remote_control));
            usbd_add_interface(0, usbd_cdc_acm_init_intf(0, &remote_data));
            usbd_add_endpoint(0, &remote_out_ep);
            usbd_add_endpoint(0, &remote_in_ep);
        }
    }
#endif
    uds_ctx->initialized = true;
    return 0;
}

int usbd_enable(struct usbd_context *uds_ctx)
{
    if (!uds_ctx->initialized) {
        return -EPERM;
    }
    if (uds_ctx->enabled) {
        return -EALREADY;
    }
    uds_ctx->enabled = true;
    return usbd_initialize(0, 0, usbd_event_handler);
}

int usbd_disable(struct usbd_context *uds_ctx)
{
    if (!uds_ctx->enabled) {
        return -EALREADY;
    }
    uds_ctx->enabled = false;
    return usbd_deinitialize(0);
}

#ifdef ZC_ROLE_RECEIVER
/* Called by the main console with the radio operation lock held. Disconnect
 * before changing EP5 direction. No updater state survives a USB transition. */
bool zc_usb_ota_active(void) { return ota_mode; }

bool zc_usb_ota_mode(bool enable)
{
    if (!usbd_ctx || !usb_configured) return false;
    if (enable == ota_mode) return true;
    if (!esb_ota_relay_enable(enable)) return false;
    unsigned key = irq_lock();
    usb_configured = false;
    usbd_disable(usbd_ctx);
    usbd_event_handler(0, USBD_EVENT_DISCONNECTED);
    irq_unlock(key);
    k_msleep(350);
    ota_mode = enable;
    usbd_ctx->initialized = false;
    return usbd_init(usbd_ctx) == 0 && usbd_enable(usbd_ctx) == 0;
}
#endif

bool usbd_can_detect_vbus(struct usbd_context *uds_ctx)
{
    (void)uds_ctx;
    return false; /* M0sense is bus powered: enable immediately */
}

/*
 * True while a host is talking on the bus: the controller latches the frame number of every start-of-frame
 * packet (one per millisecond), with or without interrupts. No change for a second means no host: a bare
 * charger, a suspended port, or no cable. Called from the tracker's power thread every 100 ms.
 */
bool zc_usb_host_present(void)
{
    static uint32_t last_frame;
    static int64_t changed_ms;
    static bool seen;
    unsigned key = irq_lock(); /* the power thread and the console's ZCSTACKS both call this */
    uint32_t frame = *(volatile uint32_t *)(0x4000D800u + 0x18u) & 0x7ffu; /* usb_frame_no */
    int64_t now = k_uptime_get();
    if (frame != last_frame) {
#if ZC_DIAGNOSTICS
        if (seen && now - changed_ms >= 1000) {
            zc_usb_host_gaps++;
            zc_usb_host_gap_ms = (uint32_t)(now - changed_ms);
        }
#endif
        last_frame = frame;
        changed_ms = now;
        seen = true;
    }
    bool present = seen && now - changed_ms < 1000;
    irq_unlock(key);
    return present;
}

const char *usbd_msg_type_string(enum usbd_msg_type type)
{
    static const char *const names[] = { "VBUS ready", "VBUS removed", "Resume", "Suspended", "Bus reset", "SOF",
                                         "UDC error", "Stack error", "CDC line coding", "CDC control line state",
                                         "DFU detach", "DFU download completed", "Configuration" };
    return (unsigned)type < ARRAY_SIZE(names) ? names[type] : "?";
}
