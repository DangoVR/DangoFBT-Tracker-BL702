#include "zc_ram_image.h"
#include "lmac154.h"
#include <stdbool.h>

#define IP ((volatile uint8_t *)0x02800000u)
#define IE (IP + 0x400)
enum { SWI = 3, TIMER0 = 52, M154 = 64 };
enum { IDLE, TX_PULL, TX_ONLY, RX_PENDING, LISTEN, DONE };
static volatile unsigned phase;
static void (*volatile calibration)(void);
static volatile bool calibrated;
static lmac154_isr_t mac_irq;
static uint16_t exchange;
static uint8_t tx[24] __attribute__((aligned(4))), rx[ZC_BODY_MAX];
static volatile int rxlen;
static bool retry;

void BL702_Delay_US(uint32_t n) {
    uint32_t t = worker_us();
    while (worker_us() - t < n) {}
}
void BL702_Delay_MS(uint32_t n) { while (n--) BL702_Delay_US(1000); }

/* RAM equivalents needed by the two archives. */
uint32_t *arch_memcpy4(uint32_t *d, const uint32_t *s, uint32_t words) {
    for (uint32_t i = 0; i < words; i++) d[i] = s[i];
    return d;
}
int abs(int v) { return v < 0 ? -v : v; }

void bl_irq_handler_get(int irq, void **p) { *p = irq == SWI ? calibration : NULL; }
void bl_irq_register(int irq, void *p) { if (irq == SWI) calibration = p; }
void bl_irq_unregister(int irq, void *p) { if (irq == SWI && calibration == p) calibration = NULL; }

static void open_rx(void) {
    if (phase == RX_PENDING) { phase = LISTEN; lmac154_enableRx(); }
}

__attribute__((interrupt("machine"))) void worker_irq(void) {
    uint32_t cause;
    __asm volatile("csrr %0, mcause" : "=r"(cause));
    if (!(cause >> 31)) worker_reset();
    switch (cause & 1023) {
    case SWI:
        if (!calibration) worker_reset();
        calibration(); /* vendor clears IP[3] in rf702_full_calibration */
        calibrated = true;
        break;
    case M154: mac_irq(); break;
    case TIMER0: IP[TIMER0] = 0; open_rx(); break;
    default: worker_reset();
    }
}

int radio_init(const struct zc_ram_args *a) {
    for (unsigned i = 0; i < 80; ++i) IE[i] = 0;
    IP[SWI] = IP[TIMER0] = IP[M154] = 0;
    /* Only software pends on TIMER0: no inherited compare interrupt. */
    *(volatile uint32_t *)0x4000a544 = 0;
    *(volatile uint32_t *)0x4000a578 = 7;
    __asm volatile("csrsi mstatus,8" ::: "memory");
    lmac154_init(); /* calls bz_phy_reset -> rf702_rf_init with private .data/.bss */
    if (!calibrated) return -1;
    mac_irq = lmac154_getInterruptHandler();
    lmac154_disableRx();
    lmac154_disableHwAutoTxAck();
    lmac154_disableFrameTypeFiltering();
    lmac154_setRxAcceptPolicy(LMAC154_RX_ACCEPT_ALL);
    lmac154_enableRxPromiscuousMode(0, 0);
    for (unsigned i = 0; i < 2; ++i) {
        lmac154_setTxDataRate(LMAC154_DATA_RATE_2M);
        lmac154_enableAutoRxDataRate();
        if (!i) BL702_Delay_US(2000);
    }
    lmac154_setTxPower(LMAC154_TX_POWER_14dBm);
    lmac154_setChannel(a->rf);
    tx[0] = 1; tx[1] = 0x10;
    memcpy(tx+3, a->addr, 5);
    exchange = worker_us();
    IE[M154] = IE[TIMER0] = 1;
    return 0;
}

void lmac154_txDoneEvent(lmac154_tx_status_t s) {
    if (phase == TX_PULL && s == LMAC154_TX_STATUS_TX_FINISHED) {
        phase = RX_PENDING;
        IP[TIMER0] = 1; /* enable RX after the vendor ISR has returned */
    } else if (phase == TX_ONLY || phase == TX_PULL) phase = DONE;
}
void lmac154_rxDoneEvent(uint8_t *f, uint8_t n, uint8_t crc_fail) {
    if (phase != LISTEN || crc_fail || n < 13 || n > 13 + sizeof(rx) ||
        f[0] != 1 || f[1] != 0x10 || f[2] != (uint8_t)(tx[2] ^ 12) ||
        memcmp(f+3, tx+3, 8)) return; /* paired address, id and exchange */
    rxlen = n - 13; /* envelope plus FCS */
    memcpy(rx, f + 11, rxlen);
    phase = DONE;
}

/* One request/response exchange, started at once: during an update the
 * receiver serves only this tracker, so there is no slot grid to keep. */
int radio_turn(const uint8_t status[11], uint8_t reply[ZC_BODY_MAX]) {
    bool pull = zc_ota_status_pulls(status[7]);
    if (!retry || !pull) exchange++;
    tx[2] = (ZC_WIRE_VERSION << 4) | (pull ? 4 : 0) | (exchange & 3);
    tx[8] = status[1]; tx[9] = exchange; tx[10] = exchange >> 8;
    unsigned off = pull ? 11 : 8;
    memcpy(tx + off, status, 11);
    rxlen = -1;
    phase = pull ? TX_PULL : TX_ONLY;
    uint32_t start = worker_us();
    lmac154_triggerTx(tx, off + 11, 0);
    while (phase != DONE && worker_us() - start < 5000) {
        if (phase == RX_PENDING) { /* lost software pend fallback */
            __asm volatile("csrci mstatus,8" ::: "memory"); open_rx();
            __asm volatile("csrsi mstatus,8" ::: "memory");
        }
    }
    __asm volatile("csrci mstatus,8" ::: "memory");
    unsigned last = phase;
    phase = IDLE;
    if (last == TX_PULL || last == TX_ONLY) lmac154_resetTx();
    lmac154_disableRx();
    IP[TIMER0] = 0;
    __asm volatile("csrsi mstatus,8" ::: "memory");
    retry = pull && rxlen < 0;
    if (rxlen > 0) memcpy(reply, rx, rxlen);
    return rxlen;
}
