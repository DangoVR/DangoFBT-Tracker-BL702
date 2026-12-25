/*
 * rftest: LMAC154 radio bring-up and TDMA timing prototype for the M0sense boards.
 *
 * The board selected by the MAC check below is the coordinator: it sends a beacon every SF_US and listens.
 * Every other board is a tracker: on each beacon it schedules one data frame in its slot.
 * Both print timing / link statistics once a second on the USB console.
 * Keys: b = boot2 USB IAP, r = reset, 0-3 = data rate, +/- = slot offset, p = tx power.
 */
#include "bflb_efuse.h"
#include "bflb_gpio.h"
#include "bflb_irq.h"
#include "bflb_mtimer.h"
#include "bflb_timer.h"
#include "board.h"
#include "bl702_glb.h"

#include "FreeRTOS.h"
#include "task.h"

#include "lmac154.h"
#include "usb_console.h"

#define PIN_LED_R GPIO_PIN_25
#define PIN_LED_G GPIO_PIN_24
#define PIN_LED_B GPIO_PIN_23

#define APP_MARK(v) (*(volatile uint32_t *)0x4000F10C = 0xA2000000u | (v))

#define IRQ_M154  (16 + 48)
#define IRQ_TIMER0 (16 + 36)

#define SF_US        5000
#define NSLOTS       10
#define DATA_LEN     27  /* MPDU without CRC */

static struct bflb_device_s *gpio;
static struct bflb_device_s *tmr;
static uint8_t mac[8];
static bool coord;
static uint8_t my_slot;

static volatile uint32_t slot0_us = 400;  /* tracker: beacon-rx-done to slot 0 TX trigger */
static volatile uint32_t slot_us = 450;
static volatile uint8_t rate = LMAC154_DATA_RATE_2M;
static volatile uint8_t txpow = LMAC154_TX_POWER_0dBm;
static volatile bool reconfig;

/* stats (written in ISRs) */
static volatile uint32_t st_tx, st_txfail, st_rx, st_crc, st_tx_dur_min = ~0u, st_tx_dur_max, st_beacons;
static volatile uint32_t st_trig_us;
static volatile uint32_t st_slot_rx[NSLOTS];
static volatile int32_t st_slot_off_min[NSLOTS], st_slot_off_max[NSLOTS];
static volatile int st_rssi[NSLOTS];
static volatile uint32_t st_last_beacon_us, st_bcn_jit_min = ~0u, st_bcn_jit_max;
static volatile uint32_t sf_count;
static volatile uint32_t t_beacon_tx;

static uint8_t bcn[12] = { 0x01, 0x00, 0x00, 'B' };
static uint8_t dat[DATA_LEN] = { 0x01, 0x00, 0x00, 'D' };

static inline uint32_t now_us(void)
{
    return (uint32_t)bflb_mtimer_get_time_us();
}

static void led_set(bool r, bool g, bool b)
{
    r ? bflb_gpio_reset(gpio, PIN_LED_R) : bflb_gpio_set(gpio, PIN_LED_R);
    g ? bflb_gpio_reset(gpio, PIN_LED_G) : bflb_gpio_set(gpio, PIN_LED_G);
    b ? bflb_gpio_reset(gpio, PIN_LED_B) : bflb_gpio_set(gpio, PIN_LED_B);
}

static void reboot_to_usb_iap(void)
{
    *(volatile uint32_t *)0x4000F100 = 0x00425355;
    __asm volatile("fence" ::: "memory");
    GLB_SW_POR_Reset();
}

static void timer_oneshot(uint32_t us)
{
    struct bflb_timer_config_s cfg = {
        .counter_mode = TIMER_COUNTER_MODE_PROLOAD,
        .clock_source = TIMER_CLKSRC_XTAL,
        .clock_div = 31, /* 32 MHz XTAL -> 1 MHz */
        .trigger_comp_id = TIMER_COMP_ID_0,
        .comp0_val = us < 3 ? 3 : us,
        .comp1_val = 0xffffffff,
        .comp2_val = 0xffffffff,
        .preload_val = 0,
    };
    bflb_timer_stop(tmr);
    bflb_timer_init(tmr, &cfg);
    bflb_timer_start(tmr);
}

static void radio_tx(uint8_t *p, uint8_t len)
{
    st_trig_us = now_us();
    lmac154_triggerTx(p, len, 0);
}

static void timer_isr(int irq, void *arg)
{
    (void)irq;
    (void)arg;
    bflb_timer_compint_clear(tmr, TIMER_COMP_ID_0);
    if (coord) {
        /* periodic: beacon */
        uint32_t sf = ++sf_count;
        bcn[2] = (uint8_t)sf;
        bcn[4] = sf;
        bcn[5] = sf >> 8;
        bcn[6] = sf >> 16;
        bcn[7] = sf >> 24;
        t_beacon_tx = now_us();
        radio_tx(bcn, sizeof(bcn));
    } else {
        bflb_timer_stop(tmr);
        radio_tx(dat, sizeof(dat));
    }
}

void lmac154_txDoneEvent(lmac154_tx_status_t s)
{
    uint32_t d = now_us() - st_trig_us;
    if (s == LMAC154_TX_STATUS_TX_FINISHED) {
        st_tx++;
        if (d < st_tx_dur_min)
            st_tx_dur_min = d;
        if (d > st_tx_dur_max)
            st_tx_dur_max = d;
    } else {
        st_txfail++;
    }
}

void lmac154_rxDoneEvent(uint8_t *rx_buf, uint8_t rx_len, uint8_t crc_fail)
{
    uint32_t t = now_us();
    if (crc_fail) {
        st_crc++;
        return;
    }
    st_rx++;
    if (coord) {
        if (rx_len >= DATA_LEN + 2 && rx_buf[3] == 'D' && rx_buf[4] < NSLOTS) {
            uint8_t s = rx_buf[4];
            int32_t off = (int32_t)(t - t_beacon_tx);
            st_slot_rx[s]++;
            if (off < st_slot_off_min[s])
                st_slot_off_min[s] = off;
            if (off > st_slot_off_max[s])
                st_slot_off_max[s] = off;
            st_rssi[s] = lmac154_getRSSI();
        }
    } else if (rx_len >= sizeof(bcn) + 2 && rx_buf[3] == 'B') {
        st_beacons++;
        if (st_last_beacon_us) {
            uint32_t dt = t - st_last_beacon_us;
            if (dt < 2 * SF_US) {
                if (dt < st_bcn_jit_min)
                    st_bcn_jit_min = dt;
                if (dt > st_bcn_jit_max)
                    st_bcn_jit_max = dt;
            }
        }
        st_last_beacon_us = t;
        dat[2] = rx_buf[2];
        memcpy(&dat[9], &rx_buf[4], 4);
        timer_oneshot(slot0_us + my_slot * slot_us);
        st_rssi[0] = lmac154_getRSSI();
    }
}

static void radio_setup(void)
{
    lmac154_disableRx();
    lmac154_setTxPower(txpow);
    lmac154_setChannel(LMAC154_CHANNEL_25);
    lmac154_setTxDataRate(rate);
    lmac154_enableAutoRxDataRate();
    lmac154_disableHwAutoTxAck();
    lmac154_enableRxPromiscuousMode(0, 0);
    lmac154_enableRx();
}

static void radio_task(void *param);

static void stats_task(void *param)
{
    int c;
    (void)param;
    for (;;) {
        for (int t = 0; t < 50; t++) {
            if (usb_console_iap_requested())
                reboot_to_usb_iap();
            while ((c = usb_console_getc()) >= 0) {
                if (c == 'r') {
                    GLB_SW_POR_Reset();
                } else if (c == 'b') {
                    usb_console_printf("reboot to boot2 USB IAP\r\n");
                    vTaskDelay(pdMS_TO_TICKS(100));
                    reboot_to_usb_iap();
                } else if (c >= '0' && c <= '3') {
                    rate = c - '0';
                    reconfig = true;
                } else if (c == '+') {
                    slot0_us += 25;
                } else if (c == '-') {
                    slot0_us -= 25;
                } else if (c == ']') {
                    slot_us += 25;
                } else if (c == '[') {
                    slot_us -= 25;
                } else if (c == 'p') {
                    txpow = (txpow + 2) % 16;
                    reconfig = true;
                }
            }
            vTaskDelay(pdMS_TO_TICKS(20));
        }
        if (reconfig) {
            reconfig = false;
            uintptr_t f = bflb_irq_save();
            radio_setup();
            bflb_irq_restore(f);
        }
        uint32_t tx = st_tx, txf = st_txfail, rx = st_rx, crc = st_crc, dmin = st_tx_dur_min, dmax = st_tx_dur_max;
        st_tx = st_txfail = st_rx = st_crc = 0;
        st_tx_dur_min = ~0u;
        st_tx_dur_max = 0;
        if (coord) {
            usb_console_printf("COORD rate=%u pw=%u tx=%lu txf=%lu txdur=%lu..%lu rx=%lu crc=%lu |", rate, txpow,
                               tx, txf, dmin, dmax, rx, crc);
            for (int s = 0; s < NSLOTS; s++) {
                if (st_slot_rx[s]) {
                    usb_console_printf(" s%d:%lu@%ld..%ld r%d", s, st_slot_rx[s], st_slot_off_min[s],
                                       st_slot_off_max[s], st_rssi[s]);
                }
                st_slot_rx[s] = 0;
                st_slot_off_min[s] = 0x7fffffff;
                st_slot_off_max[s] = -0x7fffffff;
            }
            usb_console_printf("\r\n");
        } else {
            uint32_t b = st_beacons, jmin = st_bcn_jit_min, jmax = st_bcn_jit_max;
            st_beacons = 0;
            st_bcn_jit_min = ~0u;
            st_bcn_jit_max = 0;
            usb_console_printf("TRK slot=%u rate=%u pw=%u s0=%lu sl=%lu bcn=%lu dt=%lu..%lu r%d tx=%lu txf=%lu "
                               "txdur=%lu..%lu rx=%lu crc=%lu\r\n",
                               my_slot, rate, txpow, slot0_us, slot_us, b, jmin, jmax, st_rssi[0], tx, txf, dmin,
                               dmax, rx, crc);
            led_set(false, b > 150, b <= 150);
        }
    }
}

int main(void)
{
    APP_MARK(0x01);
    board_init();
    APP_MARK(0x02);

    gpio = bflb_device_get_by_name("gpio");
    bflb_gpio_init(gpio, PIN_LED_R, GPIO_OUTPUT | GPIO_FLOAT | GPIO_SMT_EN | GPIO_DRV_0);
    bflb_gpio_init(gpio, PIN_LED_G, GPIO_OUTPUT | GPIO_FLOAT | GPIO_SMT_EN | GPIO_DRV_0);
    bflb_gpio_init(gpio, PIN_LED_B, GPIO_OUTPUT | GPIO_FLOAT | GPIO_SMT_EN | GPIO_DRV_0);
    led_set(true, false, false);

    bflb_efuse_get_chipid(mac);
    coord = (mac[2] == 0x17 && mac[3] == 0x69);
    if (mac[2] == 0x51)
        my_slot = 0;
    else if (mac[2] == 0x3B)
        my_slot = 1;
    else if (mac[2] == 0x0E)
        my_slot = 2;
    else
        my_slot = 3 + (mac[3] % 7);
    dat[4] = my_slot;
    memcpy(&dat[5], mac, 4);
    for (int i = 13; i < DATA_LEN; i++)
        dat[i] = i;

    usb_console_init(mac);
    APP_MARK(0x03);

    for (int s = 0; s < NSLOTS; s++) {
        st_slot_off_min[s] = 0x7fffffff;
        st_slot_off_max[s] = -0x7fffffff;
    }

    xTaskCreate(radio_task, "radio", 1024, NULL, 20, NULL);
    xTaskCreate(stats_task, "stats", 1024, NULL, 10, NULL);
    vTaskStartScheduler();
    for (;;) {
    }
}

/* RF calibration runs as a software IRQ through the FreeRTOS trap handler: needs a running task. */
static void radio_task(void *param)
{
    (void)param;
    lmac154_init();
    APP_MARK(0x04);
    bflb_irq_attach(IRQ_M154, (irq_callback)(void *)lmac154_getInterruptHandler(), NULL);
    bflb_irq_enable(IRQ_M154);
    radio_setup();
    APP_MARK(0x05);

    tmr = bflb_device_get_by_name("timer0");
    bflb_irq_attach(IRQ_TIMER0, timer_isr, NULL);
    bflb_irq_enable(IRQ_TIMER0);
    if (coord) {
        struct bflb_timer_config_s cfg = {
            .counter_mode = TIMER_COUNTER_MODE_PROLOAD,
            .clock_source = TIMER_CLKSRC_XTAL,
            .clock_div = 31,
            .trigger_comp_id = TIMER_COMP_ID_0,
            .comp0_val = SF_US,
            .comp1_val = 0xffffffff,
            .comp2_val = 0xffffffff,
            .preload_val = 0,
        };
        bflb_timer_init(tmr, &cfg);
        bflb_timer_start(tmr);
        led_set(false, false, true);
    }
    APP_MARK(0x06);
    vTaskDelete(NULL);
}
