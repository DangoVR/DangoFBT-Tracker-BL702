/* M0sense bench listener. No receiver stack, pairing, RF transmission or HID. */
#include <stdio.h>
#include "bflb_efuse.h"
#include "bflb_irq.h"
#include "bflb_mtimer.h"
#include "bflb_wdg.h"
#include "bl702_glb.h"
#include "board.h"
#include "FreeRTOS.h"
#include "task.h"
#include "lmac154.h"
#include "usb_console.h"
#include "zc_uf2_entry.h"
#include "frame.h"

#define IRQ_M154 (16 + 48)
#define HBN_RSV0_REG (*(volatile uint32_t *)0x4000F100)
#define CAPACITY 512u

static struct bflb_device_s *watchdog;
static struct observation queue[CAPACITY];
static volatile uint32_t head, tail, seen, dropped, bad_crc, tx_done, hw_ack;
static volatile bool streaming;

void lmac154_txDoneEvent(lmac154_tx_status_t status)
{
    (void)status;
    ++tx_done; /* always zero */
}

void lmac154_hwAutoTxAckDoneEvent(void)
{
    ++hw_ack; /* also always zero */
}

void lmac154_rxDoneEvent(uint8_t *frame, uint8_t len, uint8_t crc_fail)
{
    if (crc_fail) {
        ++bad_crc;
        return;
    }
    struct observation o = {.us = (uint32_t)bflb_mtimer_get_time_us()};
    if (len < 2 || !listener_parse(frame, len - 2u, &o)) return;
    o.number = ++seen;
    if (!streaming) return;
    o.rssi = (int8_t)lmac154_getRSSI();
    if (head - tail >= CAPACITY) {
        ++dropped;
        return;
    }
    queue[head % CAPACITY] = o;
    __asm volatile("fence" ::: "memory");
    ++head;
}

static void listen(void)
{
    /* Same RF calibration and double rate setup as esb_bl702_radio_init().
     * Channel 84 clamps to 802.15.4 channel 26 in lmac_channel_from_esb(). */
    lmac154_init();
    bflb_irq_attach(IRQ_M154, (irq_callback)(void *)lmac154_getInterruptHandler(), NULL);
    bflb_irq_enable(IRQ_M154);
    lmac154_disableRx();
    lmac154_setTxPower(LMAC154_TX_POWER_0dBm);
    lmac154_setChannel(LMAC154_CHANNEL_26);
    lmac154_setTxDataRate(LMAC154_DATA_RATE_2M);
    lmac154_enableAutoRxDataRate();
    lmac154_disableHwAutoTxAck();
    lmac154_disableFrameTypeFiltering();
    lmac154_setRxAcceptPolicy(LMAC154_RX_ACCEPT_ALL);
    lmac154_enableRxPromiscuousMode(0, 0);
    bflb_mtimer_delay_ms(2);
    lmac154_setTxDataRate(LMAC154_DATA_RATE_2M);
    lmac154_enableAutoRxDataRate();
    lmac154_disableHwAutoTxAck();
    bflb_irq_enable(3);
    lmac154_enableRx();
}

/* Copy a bounded batch. Retain it until the driver accepts it. */
static void output(void)
{
    static char buf[512];
    unsigned n = 0;
    uint32_t i = tail, limit = head;
    __asm volatile("fence" ::: "memory");
    while (i != limit && sizeof(buf) - n >= 64) {
        const struct observation *o = &queue[i % CAPACITY];
        int size = snprintf(buf + n, sizeof(buf) - n, "@P %u %u %u %u %u %d %u %u\r\n",
                            (unsigned)o->number, (unsigned)o->us, o->id, o->type, o->seq,
                            o->rssi, o->bytes, o->motion);
        if (size <= 0 || (unsigned)size >= sizeof(buf) - n) break;
        n += (unsigned)size;
        ++i;
    }
    if (n && usb_console_try_write(buf, n)) {
        __asm volatile("fence" ::: "memory");
        tail = i;
    }
}

static void command(const char *line)
{
    if (!strcmp(line, "start")) {
        if (!streaming) {
            tail = head;
            streaming = true;
        }
    } else if (!strcmp(line, "stop")) {
        streaming = false;
        tail = head;
    } else if (strcmp(line, "info")) {
        usb_console_printf("Commands: info, start, stop\r\n");
        return;
    }
    usb_console_printf("@S listener rx-only net=" LISTENER_ADDRESS " ch=84 ms=%u stream=%u seen=%u "
                       "channel_crc_fail=%u dropped=%u tx_done=%u hw_ack=%u\r\n",
                       (unsigned)bflb_mtimer_get_time_ms(), (unsigned)streaming,
                       (unsigned)seen, (unsigned)bad_crc, (unsigned)dropped, (unsigned)tx_done,
                       (unsigned)hw_ack);
}

static void run(void *arg)
{
    (void)arg;
    uint8_t id[8];
    bflb_efuse_get_chipid(id);
    listen(); /* libbl702_rf calibration uses IRQ 3 and needs the scheduler. */
    usb_console_init(id);
    char line[32];
    unsigned used = 0;
    for (;;) {
        bflb_wdg_reset_countervalue(watchdog);
        if (usb_console_iap_requested()) {
            HBN_RSV0_REG = ZC_BOOT2_UF2;
            __asm volatile("fence" ::: "memory");
            GLB_SW_POR_Reset();
        }
        if (!usb_console_ready()) {
            streaming = false;
            tail = head;
            used = 0;
        }
        int c;
        while ((c = usb_console_getc()) >= 0) {
            if (c == '\n' || c == '\r') {
                if (used && used < sizeof(line) && usb_console_ready()) {
                    line[used] = 0;
                    command(line);
                }
                used = 0;
            } else if (used < sizeof(line)) {
                line[used++] = (char)c;
            }
        }
        if (streaming && head != tail) output();
        vTaskDelay(1);
    }
}

int main(void)
{
    /* Leave a recovery window if RF calibration or USB hangs at startup. */
    HBN_RSV0_REG = ZC_BOOT2_USB(25);
    board_init();
    watchdog = bflb_device_get_by_name(BFLB_NAME_WDT);
    struct bflb_wdg_config_s cfg = {
        .clock_source = WDG_CLKSRC_32K, .clock_div = 31,
        .comp_val = 30 * 1024, .mode = WDG_MODE_RESET,
    };
    bflb_wdg_stop(watchdog);
    bflb_wdg_init(watchdog, &cfg);
    bflb_wdg_reset_countervalue(watchdog);
    bflb_wdg_start(watchdog);
    xTaskCreate(run, "listener", 1536, NULL, 10, NULL);
    vTaskStartScheduler();
    for (;;) {}
}
