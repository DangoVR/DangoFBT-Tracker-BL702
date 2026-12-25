/*
 * Enhanced ShockBurst API (platform/include/esb.h) on the BL702 LMAC154 radio.
 *
 * PTX has one reliable descriptor and an independent staged NoACK frame. PRX
 * builds replies synchronously and defers new bodies to the event task.
 *
 * Frame encoding: zc_wire.h.
 *
 * Differences from nRF ESB that the fork's timing code sees:
 *   - call->END for a 17-byte payload is ~350 us (LMAC154 TX ramp ~240 us + 4 us/byte) instead of ~244 us;
 *   - ACK turnaround is ~350 us, so the ACK wait window is ESB_BL702_ACK_WAIT_US regardless of
 *     the configured retransmit_delay (a retransmit starts as soon as the window closes).
 */
#include <errno.h>
#include <string.h>

#include <esb.h>
#include "zc_wire.h"
#include "zc_link.h"
#include "zc_slot.h"
#include "zc_watchdog.h"
#include <zephyr/kernel.h>

#include "bflb_irq.h"
#include "bflb_timer.h"
#include "lmac154.h"
#ifdef ZC_PRX
#include "prx_watch.h"
#endif
#ifdef ZC_BOARD_PCB2
#include "pcb2_fem.h"
#endif

LOG_MODULE_REGISTER(esb_bl702, LOG_LEVEL_INF);

#define IRQ_M154 (16 + 48)
#define IRQ_TIMER0 (16 + 36)

#ifndef ESB_BL702_PRX_MIN_TURN_US
#define ESB_BL702_PRX_MIN_TURN_US 300 /* RX callback entry -> ACK triggerTx, see prx_handle */
#endif
#ifndef ESB_BL702_ACK_WAIT_US
#define ESB_BL702_ACK_WAIT_US 1500
#endif
#ifndef ESB_BL702_SYNC_TURNAROUND_TICKS
#define ESB_BL702_SYNC_TURNAROUND_TICKS 8 /* 244 us at 32768 Hz */
#endif
#ifndef ZC_PATH_DIAG
#define ZC_PATH_DIAG 0
#endif
#define HDR_LEN 8
#define FCF0 0x01
#define FCF1 0x10
#define PCF_ACK 0x04
#define PID_MAX 3

enum esb_state {
    ESB_STATE_UNINITIALIZED,
    ESB_STATE_IDLE,
    ESB_STATE_PTX_TX,
    ESB_STATE_PTX_TX_ACK,
    ESB_STATE_PTX_RX_ACK,
    ESB_STATE_PRX,
    ESB_STATE_PRX_SEND_ACK,
};

#ifdef ZC_PRX
/* One outstanding turn per member, including trackers sharing a pipe. */
struct reply_cache {
    uint8_t hdr[17], body[13], len;
    uint8_t op;
    bool valid, silent;
};
static struct reply_cache replies[16], discovery_replies[16];
/* Only the solo target can receive a body larger than an ordinary PONG. */
static uint8_t long_reply[ZC_BODY_MAX];
static struct reply_cache *long_owner;
static uint8_t discovery_victim;
static struct reply_cache *request_cache(uint8_t pipe, const uint8_t *f)
{
    if (pipe) return &replies[f[8]];
    struct reply_cache *free = NULL;
    for (unsigned i=0; i<16; ++i) {
        struct reply_cache *c = &discovery_replies[i];
        if (!c->valid) free=c;
        else if (!memcmp(c->hdr+11,f+11,6)) return c;
    }
    return free ? free : &discovery_replies[discovery_victim++ & 15];
}
void zc_radio_forget_id(uint8_t id)
{
    if (id < 16) replies[id].valid = false;
    for (unsigned i=0; i<16; ++i) {
        struct reply_cache *c = &discovery_replies[i];
        if (c->len==8 && c->body[1]==id) c->valid=false;
    }
}
extern bool zc_receiver_accept(uint8_t pipe, const uint8_t *b, uint8_t n, bool request);
#endif
static struct esb_payload reliable;
static bool queued;
static struct {
    struct esb_payload *payload[CONFIG_ESB_RX_FIFO_SIZE];
    uint32_t back;
    uint32_t front;
    atomic_t count;
} rx_fifo;

static struct esb_payload rx_payload_store[CONFIG_ESB_RX_FIFO_SIZE];

static struct esb_payload ack_payload;
static uint8_t pids[CONFIG_ESB_PIPE_COUNT];

static struct esb_config esb_cfg;
#ifdef ZC_BOARD_BL702S
/* The control and data paths share the RF hardware. Only the idle TX
 * owner may change its setting, never the PONG callback. */
static uint64_t data_power_until;
static bool data_power_low;
static uint32_t power_reduced_frames, power_full_frames;
#if ZC_DIAGNOSTICS
static uint32_t power_max_us, power_early, power_at_trigger, power_busy;
#endif

void zc_power_allow(bool allowed)
{
    unsigned key = irq_lock();
    data_power_until = allowed ? zc_time_us() + ZC_POWER_LEASE_US : 0;
    irq_unlock(key);
}

void zc_power_report(void)
{
    unsigned key = irq_lock();
    bool active = data_power_until && zc_time_us() < data_power_until;
    uint32_t low = power_reduced_frames, full = power_full_frames;
    irq_unlock(key);
    printk("Data TX power: %s | +10 dBm %u, full %u frames\n",
           active ? "+10 dBm" : "full", low, full);
#if ZC_DIAGNOSTICS
    printk("Power switch max %u us | early %u, at trigger %u, busy %u\n",
           power_max_us, power_early, power_at_trigger, power_busy);
#endif
}

static void select_power(bool low)
{
    if (low == data_power_low) return;
#if ZC_DIAGNOSTICS
    uint32_t start = zc_time_us();
#endif
    lmac154_setTxPower(low ? LMAC154_TX_POWER_10dBm : (lmac154_tx_power_t)esb_cfg.tx_output_power);
    data_power_low = low;
#if ZC_DIAGNOSTICS
    uint32_t elapsed = (uint32_t)zc_time_us() - start;
    if (elapsed > power_max_us) power_max_us = elapsed;
#endif
}
#endif
static volatile enum esb_state esb_state = ESB_STATE_UNINITIALIZED;
static esb_event_handler event_handler;
static esb_ack_handler ack_handler;
static void (*rx_metadata_handler)(struct esb_payload *payload);
static esb_tx_capture_handler tx_capture_handler;

static struct {
    uint8_t base_addr_p0[4];
    uint8_t base_addr_p1[4];
    uint8_t pipe_prefixes[8];
    uint8_t num_pipes;
    uint8_t rx_pipes_enabled;
    uint32_t rf_channel;
} esb_addr = {
    .base_addr_p0 = { 0xE7, 0xE7, 0xE7, 0xE7 },
    .base_addr_p1 = { 0xC2, 0xC2, 0xC2, 0xC2 },
    .pipe_prefixes = { 0xE7, 0xC2, 0xC3, 0xC4, 0xC5, 0xC6, 0xC7, 0xC8 },
    .num_pipes = CONFIG_ESB_PIPE_COUNT,
    .rx_pipes_enabled = 0xFF,
    .rf_channel = 2,
};

static atomic_t interrupt_flags;
static uint32_t last_tx_attempts;
static uint32_t retransmits_remaining;
static struct esb_payload *current_payload;
static uint32_t tx_end_ticks;

static atomic_t rx_crc_failures, rx_fifo_full, rx_invalid_payload_length, rx_duplicates;

volatile uint32_t esb_last_ack_rx_ticks;
volatile uint32_t esb_last_ack_tx_end_ticks;
struct zc_nrf_radio_regs zc_nrf_radio; /* STATE stays 0 = Disabled for the fork's sanity checks */

/* LMAC loads words, including the last partial word. */
static uint8_t tx_frame[(17 + ZC_BODY_MAX + 3) & ~3] __attribute__((aligned(4)));
static uint8_t tx_len;
static uint16_t exchange;
static uint32_t version_mismatch;
static volatile bool stopped;
static volatile bool recovering, restore_listen; /* written in the radio ISR, read by tasks */
#ifndef ZC_PRX
static uint8_t planned[(ZC_HDR + ZC_BODY_MAX + 3) & ~3] __attribute__((aligned(4)));
#endif
static struct bflb_device_s *esb_timer;
static bool radio_ready;

/* Diagnostics for the BL702 bring-up (console "esb" dump). */
static struct esb_bl702_stats {
    uint32_t tx_frames, tx_fail, rx_frames, rx_foreign, ack_timeouts, acks_sent;
    uint32_t tx_call_to_done_min, tx_call_to_done_max;
    uint32_t acks_ok, ack_wait_min, ack_wait_max; /* PTX: TX done -> ACK frame end, us */
    uint32_t ack_wrong;                           /* PTX: frame in the ACK window that was not our ACK */
    uint32_t evt_max_us;                          /* longest event-handler run */
    uint32_t rx_in_ack;                           /* PRX: frame received while still sending an ACK */
    uint32_t tx_busy;                             /* triggerTx while a TX was still in flight */
    uint32_t tx_hist[12];                         /* TX call->done histogram, 50 us buckets from 300 us */
    uint32_t to_rf_state[5];                      /* PTX: RF state seen at ACK timeout */
    uint32_t ack_hist[16];                        /* PTX: ACK wait histogram, 100 us buckets */
    uint32_t prx_turn_max_us;                     /* PRX: rx-done entry -> ACK triggerTx */
    uint32_t crc_in_ack_wait;                     /* PTX: CRC failure while waiting for an ACK */
    uint32_t rx_off_late, rx_off_at_kick;         /* PTX: self-entered RX turned off without the timer */
    uint32_t recover_rx_off;                      /* RX found on while recovering from a failed TX */
} esb_bl702_stats = { .tx_call_to_done_min = UINT32_MAX, .ack_wait_min = UINT32_MAX };
static uint32_t tx_call_us;
static uint32_t tx_done_us;
static volatile bool tx_in_flight;
static uint32_t rx_entry_us;


static uint32_t ack_wedge_count, ack_wedge_info;
/* TX watchdog: LMAC occasionally takes ~500 ms to report a TX done (seen on one tracker, 8 in a row,
 * a 4.5 s outage). Checked from the event task, which wakes at least every 5 ms. */
#define ESB_BL702_TX_WATCHDOG_US 5000u
static uint32_t tx_watchdog_count, tx_watchdog_info;
static uint32_t tx_slow_count, tx_slow_info; /* TX done > 2 ms after the call */

/* BL702-PORT-DEBUG: per-TX timing probe (call -> triggerTx return -> M154 ISR entry -> txDone callback) */
extern volatile uint32_t zc_isr_us;
extern volatile uint32_t zc_isr_nesting;
#if ZC_PATH_DIAG
#define TXP_N 128
static struct txp {
    uint16_t done;  /* call -> txDone callback */
    uint16_t ret;   /* call -> triggerTx returned */
    uint16_t ent;   /* call -> M154 ISR entry */
    uint16_t oth;   /* time spent in other ISRs during the window */
    uint8_t len, rf, ctx, st; /* frame len, RF state before TX, bit0 ISR bit1 IRQs masked, esb state */
} txp[TXP_N];
static uint32_t txp_w;
static uint32_t txp_isr0, txp_ret_us;
static volatile uint32_t m154_entry_us;
static uint8_t txp_len, txp_rf, txp_ctx, txp_st;
static void (*lmac_isr)(void);
static void m154_isr_wrap(int irq, void *arg)
{
    (void)irq;
    (void)arg;
    m154_entry_us = (uint32_t)zc_time_us();
    lmac_isr();
}

#endif

#if ZC_DIAGNOSTICS
void esb_bl702_dump(void)
{
#ifdef ZC_BOARD_PCB2
    pcb2_fem_dump();
#endif
    printk("  radio wire v2 mismatch %u\n", (unsigned)version_mismatch);
    struct esb_bl702_stats *s = &esb_bl702_stats;
    printk("  esb ack wedges %u info %08x | tx watchdog %u info %08x | slow tx %u info %08x\n",
           (unsigned)ack_wedge_count, (unsigned)ack_wedge_info, (unsigned)tx_watchdog_count,
           (unsigned)tx_watchdog_info, (unsigned)tx_slow_count, (unsigned)tx_slow_info);
    printk("  esb tx %u fail %u busy %u call->done %u..%u us | rx %u foreign %u crc %u dup %u fifo_full %u in_ack %u\n",
           (unsigned)s->tx_frames, (unsigned)s->tx_fail, (unsigned)s->tx_busy, (unsigned)s->tx_call_to_done_min,
           (unsigned)s->tx_call_to_done_max, (unsigned)s->rx_frames, (unsigned)s->rx_foreign,
           (unsigned)atomic_get(&rx_crc_failures), (unsigned)atomic_get(&rx_duplicates),
           (unsigned)atomic_get(&rx_fifo_full), (unsigned)s->rx_in_ack);
    printk("  esb acks_sent %u | ack ok %u timeout %u wrong %u wait %u..%u us | evt max %u us | state %d ch %u\n",
           (unsigned)s->acks_sent, (unsigned)s->acks_ok, (unsigned)s->ack_timeouts, (unsigned)s->ack_wrong,
           (unsigned)s->ack_wait_min, (unsigned)s->ack_wait_max, (unsigned)s->evt_max_us, (int)esb_state,
           (unsigned)esb_addr.rf_channel);
    printk("  esb rf state %d disabled %u tx_in_flight %d | rx-off after tx: late %u at kick %u, in recovery %u\n",
           (int)lmac154_getRFState(), (unsigned)lmac154_isDisabled(), (int)tx_in_flight, (unsigned)s->rx_off_late,
           (unsigned)s->rx_off_at_kick, (unsigned)s->recover_rx_off);
    printk("  esb tx hist(300+50us):");
    for (int i = 0; i < 12; i++) {
        printk(" %u", (unsigned)s->tx_hist[i]);
    }
    printk("\n");
    printk("  esb rf state at ack timeout: rx %u rx_doing %u tx %u idle %u other %u\n", (unsigned)s->to_rf_state[1],
           (unsigned)s->to_rf_state[2], (unsigned)s->to_rf_state[3], (unsigned)s->to_rf_state[4],
           (unsigned)s->to_rf_state[0]);
    printk("  esb ack hist(100us):");
    for (int i = 0; i < 16; i++) {
        printk(" %u", (unsigned)s->ack_hist[i]);
    }
    printk(" | prx turn max %u us | crc in ack wait %u\n", (unsigned)s->prx_turn_max_us, (unsigned)s->crc_in_ack_wait);
#if ZC_PATH_DIAG
    {
        uint32_t w = txp_w, n = w < 8 ? w : 8;
        printk("  txp n %u: done ret ent oth len rf ctx st\n", (unsigned)w);
        for (uint32_t i = 0; i < n; i++) {
            struct txp *e = &txp[(w - n + i) % TXP_N];
            printk("  txp %u %u %u %u %u %u %u %u\n", e->done, e->ret, e->ent, e->oth, e->len, e->rf, e->ctx, e->st);
        }
        txp_w = 0;
    }
#endif
    s->prx_turn_max_us = 0;
    s->tx_call_to_done_min = UINT32_MAX;
    s->tx_call_to_done_max = 0;
    s->ack_wait_min = UINT32_MAX;
    s->ack_wait_max = 0;
    s->evt_max_us = 0;
}
#endif

/* ------------------------------------------------------------------ helpers */
static inline uint32_t now_ticks(void)
{
    return (uint32_t)k_uptime_ticks();
}

static inline bool lmac_irq_pending(void)
{
    /* Check both the LMAC event register and the interrupt controller. */
    return *(volatile uint32_t *)0x4c000030 || *(volatile uint8_t *)(0x02800000 + IRQ_M154);
}

/*
 * Event delivery. nRF ESB raises a low-priority software interrupt that the radio and timer
 * interrupts preempt. BL702 interrupts do not nest, so an "interrupt" here would hold off the
 * radio for the whole (long) fork event handler and its logging: ACKs went out late and the peer
 * timed out. The handler runs in a task above every Zephyr thread instead: threads still see it
 * as non-preemptible, irq_lock() still excludes it, and radio interrupts stay on time.
 */
static TaskHandle_t evt_task_handle;
static volatile bool evt_servicing;

/* Several callers hold irq_lock (zc_radio_kick, esb_start_tx, esb_is_idle's
 * unwedge path); zc_notify_give defers the switch until the lock is gone. */
static void set_evt_interrupt(void)
{
    zc_notify_give(evt_task_handle);
}

static void evt_irq_handler(void)
{
    struct esb_evt event;
    uint32_t interrupts = (uint32_t)atomic_clear(&interrupt_flags);

    event.tx_attempts = last_tx_attempts;
    if (event_handler == NULL) {
        return;
    }
    if (interrupts & BIT(ESB_EVENT_TX_SUCCESS)) {
        event.evt_id = ESB_EVENT_TX_SUCCESS;
        event_handler(&event);
    }
    if (interrupts & BIT(ESB_EVENT_TX_FAILED)) {
        event.evt_id = ESB_EVENT_TX_FAILED;
        event_handler(&event);
    }
    if (interrupts & BIT(ESB_EVENT_RX_RECEIVED)) {
        event.evt_id = ESB_EVENT_RX_RECEIVED;
        event_handler(&event);
    }
}

static void timer_stop(void)
{
    bflb_timer_stop(esb_timer);
    bflb_timer_compint_clear(esb_timer, TIMER_COMP_ID_0);
}

static void timer_oneshot(uint32_t us)
{
    struct bflb_timer_config_s cfg = {
        .counter_mode = TIMER_COUNTER_MODE_PROLOAD,
        .clock_source = TIMER_CLKSRC_XTAL,
        .clock_div = 31, /* 32 MHz -> 1 MHz */
        .trigger_comp_id = TIMER_COMP_ID_0,
        .comp0_val = us < 3 ? 3 : us,
        .comp1_val = 0xffffffff,
        .comp2_val = 0xffffffff,
        .preload_val = 0,
    };
    bflb_timer_stop(esb_timer);
    /*
     * The counter keeps its value across stop and init; only a match reloads it (to 0). A wait stopped
     * early, by an ACK, left it past the next small compare value, so that one-shot never fired and
     * rx_on_pending stayed set: the tracker sent nothing after its first ACKed PING. The match is an
     * equality, so arm it relative to the current count (wraps mod 2^32).
     */
    uint32_t count = bflb_timer_get_countervalue(esb_timer);
    bflb_timer_init(esb_timer, &cfg);
    bflb_timer_set_compvalue(esb_timer, TIMER_COMP_ID_0, count + cfg.comp0_val - 2);
    bflb_timer_start(esb_timer);
}

static uint8_t lmac_channel_from_esb(uint32_t ch)
{
    /* nRF: 2400 + ch MHz; 802.15.4 channel 11..26: 2405 + 5 (k - 11) MHz */
    int f = 2400 + (int)ch;
    int k = (f - 2405 + 2) / 5;
    if (k < 0) {
        k = 0;
    }
    if (k > 15) {
        k = 15;
    }
    return (uint8_t)k;
}

static void radio_apply_channel_power(void)
{
#ifdef ZC_BOARD_PCB2
    /* 0 dBm is both the LMAC minimum and the board's maximum PA drive. */
    esb_cfg.tx_output_power = LMAC154_TX_POWER_0dBm;
    lmac154_setTxPower(LMAC154_TX_POWER_0dBm);
#else
    int p = esb_cfg.tx_output_power;
    if (p < 0) {
        p = 0;
    }
    if (p > 14) {
        p = 14;
    }
    lmac154_setTxPower((lmac154_tx_power_t)p);
#ifdef ZC_BOARD_BL702S
    data_power_low = false;
    data_power_until = 0;
#endif
#endif
    lmac154_setChannel((lmac154_channel_t)lmac_channel_from_esb(esb_addr.rf_channel));
}

static const uint8_t *pipe_base(uint8_t pipe)
{
    return pipe == 0 ? esb_addr.base_addr_p0 : esb_addr.base_addr_p1;
}

static void build_header(uint8_t *f, uint8_t pipe, uint8_t pid, uint8_t flags)
{
    f[0] = FCF0;
    f[1] = FCF1;
    f[2] = (ZC_WIRE_VERSION << 4) | (pid & 3) | flags;
    f[3] = esb_addr.pipe_prefixes[pipe];
    memcpy(&f[4], pipe_base(pipe), 4);
}

/* Returns pipe index or -1 */
static int match_pipe(const uint8_t *f, bool any_enabled)
{
    for (int p = 0; p < esb_addr.num_pipes && p < CONFIG_ESB_PIPE_COUNT; p++) {
        if (any_enabled && !(esb_addr.rx_pipes_enabled & BIT(p))) {
            continue;
        }
        if (f[3] == esb_addr.pipe_prefixes[p] && memcmp(&f[4], pipe_base(p), 4) == 0) {
            return p;
        }
    }
    return -1;
}

static volatile bool rx_off_after_tx;
static void radio_tx(const uint8_t *frame, uint8_t len)
{
    rx_off_after_tx = false;
    tx_call_us = (uint32_t)zc_time_us();
    if (tx_in_flight) {
        esb_bl702_stats.tx_busy++;
    }
    tx_in_flight = true;
#if ZC_PATH_DIAG
    {
        unsigned long mst;
        __asm volatile("csrr %0, mstatus" : "=r"(mst));
        txp_len = len;
        txp_rf = (uint8_t)lmac154_getRFState();
        txp_ctx = (zc_isr_nesting ? 1 : 0) | ((mst & 8) ? 0 : 2);
        txp_st = (uint8_t)esb_state;
        txp_isr0 = zc_isr_us;
        m154_entry_us = tx_call_us;
    }
    tx_call_us = (uint32_t)zc_time_us(); /* re-stamp: exclude the probe's own reads */
#endif
#ifdef ZC_BOARD_PCB2
    if (!pcb2_fem_prepare_tx()) {
        lmac154_txDoneEvent(LMAC154_TX_STATUS_TX_ABORTED);
        return;
    }
#endif
    lmac154_triggerTx((uint8_t *)frame, len, 0);
#if ZC_PATH_DIAG
    txp_ret_us = (uint32_t)zc_time_us();
#endif
}

static void reset_fifos(void)
{
    queued = false;
    rx_fifo.back = 0;
    rx_fifo.front = 0;
    atomic_clear(&rx_fifo.count);
}

static void initialize_fifos(void)
{
    reset_fifos();
    for (size_t i = 0; i < CONFIG_ESB_RX_FIFO_SIZE; i++) {
        rx_fifo.payload[i] = &rx_payload_store[i];
    }
}

static bool rx_fifo_push(const uint8_t *data, uint8_t len, uint8_t pipe, uint8_t pid, bool noack, int8_t rssi,
                         uint32_t end_ticks)
{
    if (atomic_get(&rx_fifo.count) >= CONFIG_ESB_RX_FIFO_SIZE) {
        atomic_inc(&rx_fifo_full);
        return false;
    }
    if (len > CONFIG_ESB_MAX_PAYLOAD_LENGTH) {
        atomic_inc(&rx_invalid_payload_length);
        return false;
    }
    struct esb_payload *r = rx_fifo.payload[rx_fifo.back];
    r->length = len;
    memcpy(r->data, data, len);
    r->pipe = pipe;
    r->rssi = rssi;
    r->pid = pid;
    r->noack = noack;
    r->rx_ticks = end_ticks;
    r->rx_context = 0;
#ifndef ZC_PRX
    /* rx_context is otherwise unused on PTX. Both times are from the
     * successful attempt, not the task that originally queued the PING. */
    r->tx_rtt_ticks = (tx_done_us - tx_call_us) * 512u / 15625u + ESB_BL702_SYNC_TURNAROUND_TICKS;
    r->tx_ref_ticks = tx_end_ticks + ESB_BL702_SYNC_TURNAROUND_TICKS;
#endif
    r->rx_pose = false;
    if (rx_metadata_handler) {
        rx_metadata_handler(r);
    }
    if (++rx_fifo.back >= CONFIG_ESB_RX_FIFO_SIZE) {
        rx_fifo.back = 0;
    }
    atomic_inc(&rx_fifo.count);
    return true;
}

/* ------------------------------------------------------------------ PTX */
static int start_tx_transaction(void)
{
#ifdef ZC_BOARD_BL702S
    /* Reliable traffic, PING and discovery always use full power. */
    if (data_power_low && lmac154_getRFState() != LMAC154_RF_STATE_IDLE) {
#if ZC_DIAGNOSTICS
        ++power_busy;
#endif
        return -EBUSY;
    }
#if ZC_DIAGNOSTICS
    if (data_power_low) ++power_at_trigger;
#endif
    select_power(false);
#endif
    current_payload = &reliable;
    bool ack = !current_payload->noack || !esb_cfg.selective_auto_ack;

    if (tx_capture_handler && !current_payload->noack) {
        tx_capture_handler(current_payload->data[0], current_payload->length, false, 0, false, true);
    }
    uint8_t pipe = current_payload->pipe;
    unsigned h = zc_head_len(pipe, ack ? ZC_REQUEST : 0);
    build_header(tx_frame, pipe, current_payload->pid, ack ? ZC_REQUEST : 0);
    if (ack) {
        tx_frame[8] = pipe ? current_payload->data[1] : ZC_PAIR_ID;
        zc_put16(tx_frame + 9, ++exchange);
        if (!pipe) memcpy(tx_frame + 11, current_payload->data + 2, 6);
    }
    memcpy(tx_frame + h, current_payload->data, current_payload->length);
    tx_len = h + current_payload->length;
#ifndef ZC_PRX
    extern bool tdma_ping_kick_ok(void);
    if (pipe && ack && current_payload->data[0]==0xf0 && !tdma_ping_kick_ok()) return -EAGAIN;
#endif
    if (ack) {
        retransmits_remaining = esb_cfg.retransmit_count;
        esb_state = ESB_STATE_PTX_TX_ACK;
    } else {
        esb_state = ESB_STATE_PTX_TX;
    }
    radio_tx(tx_frame, tx_len);
    return 0;
}

static void ptx_retransmit(void)
{
    esb_state = ESB_STATE_PTX_TX_ACK;
    radio_tx(tx_frame, tx_len);
}

static void ptx_rx_off_after_tx(void);
static void ptx_tx_done_noack(void)
{
    ptx_rx_off_after_tx();
    if (!current_payload) { /* planned frame, never in the FIFO */
        esb_state = ESB_STATE_IDLE;
        return;
    }
    if (tx_capture_handler && current_payload) {
        tx_capture_handler(current_payload->data[0], current_payload->length, true, 1, true, false);
    }
    last_tx_attempts = 1;
    atomic_set_bit(&interrupt_flags, ESB_EVENT_TX_SUCCESS);
    queued = false;
    esb_state = ESB_STATE_IDLE;
    set_evt_interrupt();
}

/*
 * RX on/off requested from inside an LMAC154 callback does not stick: the MAC restores the RF state
 * it had before the event when its interrupt handler returns (an enableRx() in txDone left the radio
 * idle and the ACK was missed; a disableRx() in rxDone left it listening). Both are therefore done
 * from the timer interrupt, which runs as soon as the MAC interrupt returns.
 */
static volatile bool rx_on_pending, rx_off_pending;

#define CLIC_INTIP_TIMER0 (*(volatile uint8_t *)(0x02800000 + IRQ_TIMER0))

static inline void timer_irq_pend(void)
{
    CLIC_INTIP_TIMER0 = 1;
}

/*
 * The radio enters RX by itself after every TX-done (0..110 us later, measured on every frame; the
 * vendor ISR does not ask for it) and stays there until a frame arrives. An ACKed frame wants that.
 * A NoACK frame does not: zc_radio_kick refuses a radio that is not idle, so the tracker could send
 * its next frame only after hearing somebody else. Five trackers at rest hid this, each freed by its
 * neighbour's frame 1.8 ms later; in a full-rate layout, or alone, the rate fell to a few frames per
 * second and the receive stage stayed powered in between. Turn RX off once it has come on.
 *
 * This is its own flag, not rx_off_pending: that one means "off at once" and esb_is_idle() serves it
 * early, which here would cancel the timer before the radio has entered RX. While rx_off_after_tx is
 * set the driver is not idle (esb_is_idle), so no TX starts and the OTA handoff waits. The wait is
 * bounded by time as well, in case the compare match is lost.
 */
#define ESB_BL702_RX_OFF_AFTER_TX_US 150
static void ptx_rx_off_after_tx(void)
{
    rx_on_pending = false;
    rx_off_after_tx = true;
    timer_oneshot(ESB_BL702_RX_OFF_AFTER_TX_US);
}

static void ptx_tx_done_ack(void)
{
    tx_end_ticks = now_ticks();
    esb_state = ESB_STATE_PTX_RX_ACK;
    rx_off_pending = false;
    rx_on_pending = true;
    /* the software pend is occasionally lost (seen: rx_on_pending left set, INTIP clear); a real
     * compare match a few us out backs it up */
    timer_oneshot(20);
    timer_irq_pend();
}

static void ptx_ack_failed(void)
{
    lmac154_disableRx();
    if (retransmits_remaining-- == 0) {
        last_tx_attempts = esb_cfg.retransmit_count + 1;
        if (tx_capture_handler && current_payload) {
            tx_capture_handler(current_payload->data[0], current_payload->length, false, (uint8_t)last_tx_attempts,
                               false, false);
        }
        atomic_set_bit(&interrupt_flags, ESB_EVENT_TX_FAILED);
        esb_state = ESB_STATE_IDLE;
        set_evt_interrupt();
    } else {
        ptx_retransmit();
    }
}

static void ptx_ack_received(const uint8_t *payload, uint8_t len, uint8_t pid, int8_t rssi, uint32_t end_ticks)
{
    timer_stop();
    rx_on_pending = false; /* RX was already on; the ACK wait this flag would start is over */
    lmac154_disableRx();
    last_tx_attempts = esb_cfg.retransmit_count - retransmits_remaining + 1;
    if (tx_capture_handler && current_payload) {
        tx_capture_handler(current_payload->data[0], current_payload->length, false, (uint8_t)last_tx_attempts, true,
                           false);
    }
    atomic_set_bit(&interrupt_flags, ESB_EVENT_TX_SUCCESS);
    /*
     * Time sync reference (the fork's T4). On nRF the ACK ends a fixed ~250 us after the PING's END,
     * which is also the moment the receiver stamps T2. Here the receiver builds the PONG in software,
     * so the ACK arrives 0.5..1.2 ms later with that much jitter: stamp T4 as our own TX end plus the
     * nominal nRF turnaround instead. The receiver's T2 pairs with exactly that TX end.
     */
    esb_last_ack_rx_ticks = tx_end_ticks + ESB_BL702_SYNC_TURNAROUND_TICKS;
    esb_last_ack_tx_end_ticks = tx_end_ticks;
    uint8_t pipe = current_payload ? current_payload->pipe : 0;
    queued = false;
    if (len > 0) {
        if (rx_fifo_push(payload, len, pipe, pid, false, rssi, end_ticks)) {
            atomic_set_bit(&interrupt_flags, ESB_EVENT_RX_RECEIVED);
        }
    }
    esb_state = ESB_STATE_IDLE;
    rx_off_pending = true;
    timer_irq_pend();
    set_evt_interrupt();
}

/* ------------------------------------------------------------------ PRX */
#ifdef ZC_PRX
static struct prx_watch listen_watch;
static uint32_t rx_enables, rx_restarts;

/* lmac154_enableRx records the request even when its internal idle check
 * skips RX_ON. The driver can then stay in PRX with no more radio IRQs.
 * Check from the event task, which also wakes when the air is quiet. */
static void prx_check_listen(uint32_t now)
{
    static uint32_t last_check;
    if (now - last_check < 100000) return;
    last_check = now;
    unsigned key = irq_lock();
    if (esb_state != ESB_STATE_PRX || stopped || recovering || tx_in_flight || lmac_irq_pending())
        goto out;
#ifdef ZC_BOARD_PCB2
    if (!pcb2_fem_active()) goto out;
#endif
    lmac154_rf_state_t rf = lmac154_getRFState();
    /* A frame could have arrived before irq_lock. Sample time again here. */
    enum prx_action action = prx_check(&listen_watch, (uint32_t)zc_time_us(),
                                       rf == LMAC154_RF_STATE_IDLE, rf == LMAC154_RF_STATE_RX);
    if (action == PRX_RESTART) {
        /* Restore the current channel in RAM. Preserve the FIFO, exchange
         * cache, member state and durable channel selection. */
        lmac154_disableRx();
        radio_apply_channel_power();
#ifdef ZC_BOARD_PCB2
        pcb2_fem_radio(true);
#endif
        rx_restarts++;
    } else if (action == PRX_ENABLE) {
        rx_enables++;
    }
    if (action != PRX_WAIT) lmac154_enableRx();
out:
    irq_unlock(key);
}

void esb_bl702_print_link(void)
{
    lmac154_rf_state_t rf = lmac154_getRFState();
    const char *state = rf == LMAC154_RF_STATE_RX ? "listening" :
                        rf == LMAC154_RF_STATE_RX_DOING ? "receiving" :
                        rf == LMAC154_RF_STATE_TX ? "sending" : "idle";
    printk("Receiver TX %d dBm fixed | RF %s | RX idle retries %u, silent restarts %u, TX timeouts %u\n",
           (int)lmac154_getTxPower(), state, (unsigned)rx_enables,
           (unsigned)rx_restarts, (unsigned)tx_watchdog_count);
}

static void prx_handle(const uint8_t *f, uint8_t flen, uint8_t pipe, uint32_t end_ticks, int8_t rssi)
{
#ifdef ZC_BOARD_PCB2
    if (!pcb2_fem_tx_ready()) return; /* no pairing/ACK side effects while suspended */
#endif
    bool request = (f[2] & ZC_REQUEST) != 0;
    if (f[2] & ZC_REPLY) return;
    unsigned h = zc_head_len(pipe, f[2]);
    const uint8_t *data = f + h;
    uint8_t n = flen - h;
    if (request && (pipe ? n < 2 || data[1] != f[8] : n != 8 || memcmp(f+11,data+2,6))) return;
    uint8_t pid = f[2] & 3;
    if (!zc_receiver_accept(pipe, data, n, request)) return;
    listen_watch = (struct prx_watch){.last_rx_us = rx_entry_us, .linked = true};
    struct reply_cache *c = request ? request_cache(pipe,f) : NULL;
    bool repeated = c && c->valid && c->op == data[0] && !memcmp(c->hdr, f, h);
    if (repeated) {
        atomic_inc(&rx_duplicates);
    } else {
        /* Admission after a reboot starts a new stream on a confirm PING;
         * the first worker pull likewise starts its own exchange counter. */
        if (c && c->valid && (pipe || !memcmp(c->hdr+11,f+11,6)) &&
            (int16_t)(zc_le16(f+9)-zc_le16(c->hdr+9))<=0 &&
            !(pipe==0 && data[1]==0) && !(pipe && data[0]==0xf0 && data[7]==0x80) &&
            !(data[0]==ZC_STATUS && c->op!=ZC_STATUS)) return;
        if (atomic_get(&rx_fifo.count) >= CONFIG_ESB_RX_FIFO_SIZE) {
            atomic_inc(&rx_fifo_full);
            return;
        }
        if (c) {
            bool has = false, silent = false;
            if (ack_handler) ack_handler(data, n, pipe, end_ticks, &ack_payload, &has, &silent);
            memcpy(c->hdr, f, h);
            c->op = data[0];
            c->silent = silent;
            c->len = has && ack_payload.length <= ZC_BODY_MAX ? ack_payload.length : 0;
            if (c->len > sizeof c->body) {
                if (long_owner && long_owner != c) long_owner->valid=false;
                long_owner=c;
                memcpy(long_reply,ack_payload.data,c->len);
            } else {
                if (long_owner == c) long_owner = NULL; /* its long reply is gone; nothing to invalidate later */
                memcpy(c->body,ack_payload.data,c->len);
            }
            c->valid = true;
        }
        if ((!c || !c->silent) && rx_fifo_push(data, n, pipe, pid, !request, rssi, end_ticks)) {
            atomic_set_bit(&interrupt_flags, ESB_EVENT_RX_RECEIVED);
            set_evt_interrupt();
        }
    }
    if (!c || c->silent || tx_in_flight) return;
    memcpy(tx_frame, c->hdr, h);
    tx_frame[2] ^= ZC_REQUEST | ZC_REPLY;
    memcpy(tx_frame+h, c->len>sizeof c->body ? long_reply : c->body, c->len);
    esb_state = ESB_STATE_PRX_SEND_ACK;
    while ((uint32_t)zc_time_us() - rx_entry_us < ESB_BL702_PRX_MIN_TURN_US) {}
    lmac154_disableRx();
    radio_tx(tx_frame, h + c->len);
    set_evt_interrupt();
    esb_bl702_stats.acks_sent++;
}
#endif

/* ------------------------------------------------------------------ LMAC154 callbacks (radio ISR) */
void lmac154_txDoneEvent(lmac154_tx_status_t tx_status)
{
    if (!tx_in_flight) return; /* completion after reset */
    tx_done_us = (uint32_t)zc_time_us();
#ifdef ZC_BOARD_PCB2
    pcb2_fem_tx_done(); /* physical completion, error, or watchdog after resetTx */
#endif
    tx_in_flight = false;
    uint32_t d = tx_done_us - tx_call_us;
    if (d < esb_bl702_stats.tx_call_to_done_min) {
        esb_bl702_stats.tx_call_to_done_min = d;
    }
    if (d > esb_bl702_stats.tx_call_to_done_max) {
        esb_bl702_stats.tx_call_to_done_max = d;
    }
    {
        uint32_t b = d < 300 ? 0 : (d - 300) / 50;
        esb_bl702_stats.tx_hist[b > 11 ? 11 : b]++;
    }
#if ZC_PATH_DIAG
    {
        struct txp *e = &txp[txp_w++ % TXP_N];
        e->done = d > 65535 ? 65535 : (uint16_t)d;
        e->ret = (uint16_t)(txp_ret_us - tx_call_us);
        e->ent = (uint16_t)(m154_entry_us - tx_call_us);
        e->oth = (uint16_t)(zc_isr_us - txp_isr0);
        e->len = txp_len;
        e->rf = txp_rf;
        e->ctx = txp_ctx;
        e->st = txp_st;
    }
#endif
    if (d > 2000) {
        tx_slow_count++;
        tx_slow_info = (uint32_t)tx_status | ((uint32_t)esb_state << 16) | ((d / 1000 > 255 ? 255u : d / 1000) << 24);
    }
    if (tx_status == LMAC154_TX_STATUS_TX_FINISHED) {
        esb_bl702_stats.tx_frames++;
    } else {
        esb_bl702_stats.tx_fail++;
        timer_stop();
        CLIC_INTIP_TIMER0 = 0;
        rx_on_pending = rx_off_pending = rx_off_after_tx = false;
        restore_listen = esb_state == ESB_STATE_PRX_SEND_ACK;
        lmac154_disableRx();
        recovering = true;
        esb_state = ESB_STATE_IDLE;
        if (!restore_listen && current_payload) atomic_set_bit(&interrupt_flags, ESB_EVENT_TX_FAILED);
        set_evt_interrupt();
        return;
    }

    switch (esb_state) {
    case ESB_STATE_PTX_TX:
        ptx_tx_done_noack();
        break;
    case ESB_STATE_PTX_TX_ACK:
        ptx_tx_done_ack();
        break;
    case ESB_STATE_PRX_SEND_ACK:
        esb_state = ESB_STATE_PRX;
        lmac154_enableRx();
        break;
    default:
        break;
    }
}

void lmac154_rxDoneEvent(uint8_t *rx_buf, uint8_t rx_len, uint8_t crc_fail)
{
    uint32_t end_ticks = now_ticks();
    rx_entry_us = (uint32_t)zc_time_us();
    if (crc_fail) {
        if (esb_state == ESB_STATE_PTX_RX_ACK) {
            esb_bl702_stats.crc_in_ack_wait++;
        }
        atomic_inc(&rx_crc_failures);
        return;
    }
    if (rx_len >= HDR_LEN + 2 && rx_buf[0] == FCF0 &&
        (!rx_buf[1] || (rx_buf[1] == FCF1 && rx_buf[2] >> 4 != ZC_WIRE_VERSION))) version_mismatch++;
    if (rx_len < HDR_LEN + 2 || rx_buf[0] != FCF0 || rx_buf[1] != FCF1) {
        esb_bl702_stats.rx_foreign++;
        return;
    }
    uint8_t flen = rx_len - 2; /* strip FCS */
    int pipe = match_pipe(rx_buf, esb_state != ESB_STATE_PTX_RX_ACK);
    if (pipe < 0 || !zc_frame_ok(rx_buf, flen, pipe)) return;
    unsigned h = zc_head_len(pipe, rx_buf[2]);
    int8_t rssi = (int8_t)(-lmac154_getRSSI()); /* nRF RSSISAMPLE convention: positive magnitude */
    esb_bl702_stats.rx_frames++;

    switch (esb_state) {
    case ESB_STATE_PTX_RX_ACK: {
        if (!current_payload || pipe != current_payload->pipe || !zc_reply_ok(tx_frame,tx_len,rx_buf,flen,pipe)) {
            esb_bl702_stats.ack_wrong++;
            return;
        }
        uint8_t pid = rx_buf[2] & 3;
        uint32_t w = (uint32_t)zc_time_us() - tx_done_us;
        esb_bl702_stats.acks_ok++;
        esb_bl702_stats.ack_hist[w / 100 > 15 ? 15 : w / 100]++;
        if (w < esb_bl702_stats.ack_wait_min) {
            esb_bl702_stats.ack_wait_min = w;
        }
        if (w > esb_bl702_stats.ack_wait_max) {
            esb_bl702_stats.ack_wait_max = w;
        }
        ptx_ack_received(rx_buf+h, flen-h, pid, rssi, end_ticks);
        break;
    }
    case ESB_STATE_PRX_SEND_ACK:
        esb_bl702_stats.rx_in_ack++;
        /* fallthrough */
    case ESB_STATE_PRX:
#ifdef ZC_PRX
        prx_handle(rx_buf, flen, pipe, end_ticks, rssi);
#endif
        break;
    default:
        break;
    }
}

static void esb_timer_isr(int irq, void *arg)
{
    (void)irq;
    (void)arg;
    CLIC_INTIP_TIMER0 = 0;
    bool fired = bflb_timer_get_compint_status(esb_timer, TIMER_COMP_ID_0);
    if (rx_on_pending) {
        rx_on_pending = false;
        timer_stop(); /* also clears the backup compare match */
        if (esb_state == ESB_STATE_PTX_RX_ACK) {
            lmac154_enableRx();
            timer_oneshot(ESB_BL702_ACK_WAIT_US);
        }
        return;
    }
    if (rx_off_pending) {
        rx_off_pending = false;
        if (esb_state == ESB_STATE_IDLE && !tx_in_flight) {
            lmac154_disableRx();
        }
    }
    if (!fired) {
        return;
    }
    timer_stop();
    if (rx_off_after_tx) {
        rx_off_after_tx = false;
        if (esb_state == ESB_STATE_IDLE && !tx_in_flight) {
            lmac154_disableRx();
        }
        return;
    }
    if (esb_state == ESB_STATE_PTX_RX_ACK) {
        uint8_t st = (uint8_t)lmac154_getRFState();
        esb_bl702_stats.to_rf_state[st > 4 ? 0 : st]++;
        esb_bl702_stats.ack_timeouts++;
        ptx_ack_failed();
    }
}

#define EVT_TASK_STACK_WORDS ((2048 + ZC_STACK_EXTRA) / sizeof(StackType_t))
static StaticTask_t evt_task_tcb;
static StackType_t evt_task_stack[EVT_TASK_STACK_WORDS];

static void ptx_unwedge(void);
static void evt_task(void *arg)
{
    (void)arg;
    vTaskSetThreadLocalStoragePointer(NULL, 0, NULL);
    for (;;) {
        ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS((tx_in_flight || restore_listen || esb_state == ESB_STATE_PTX_RX_ACK) ? 5 : 490));
        ptx_unwedge();
        if (tx_in_flight && (uint32_t)zc_time_us() - tx_call_us > ESB_BL702_TX_WATCHDOG_US) {
            unsigned int key = irq_lock();
            if (tx_in_flight && (uint32_t)zc_time_us() - tx_call_us > ESB_BL702_TX_WATCHDOG_US) {
                tx_watchdog_count++;
                tx_watchdog_info = (uint32_t)esb_state | ((uint32_t)lmac154_getRFState() << 8);
                lmac154_resetTx();
                lmac154_txDoneEvent(LMAC154_TX_STATUS_TX_ABORTED); /* fails this attempt, advances the PTX FSM */
            }
            irq_unlock(key);
        }
        uint32_t t0 = (uint32_t)zc_time_us();
#ifdef ZC_PRX
        prx_check_listen(t0);
#endif
        if (restore_listen) {
            unsigned key = irq_lock();
            if (restore_listen && esb_is_idle()) {
                esb_state = ESB_STATE_PRX;
                restore_listen = false;
                lmac154_enableRx();
            }
            irq_unlock(key);
        }
        evt_servicing=true;
        evt_irq_handler();
        evt_servicing=false;
        if (atomic_get(&rx_fifo.count)) {
            atomic_set_bit(&interrupt_flags, ESB_EVENT_RX_RECEIVED);
            set_evt_interrupt();
        }
        zc_wd_check(ZW_EVT);
        uint32_t d = (uint32_t)zc_time_us() - t0;
        if (d > esb_bl702_stats.evt_max_us) {
            esb_bl702_stats.evt_max_us = d;
        }
    }
}

/* ------------------------------------------------------------------ init (radio needs a running task: RF calibration uses IRQ 3) */

int esb_bl702_radio_init(void)
{
    if (radio_ready) {
        return 0;
    }
    lmac154_init();
#ifdef ZC_BOARD_PCB2
    lmac154_setTxPower(LMAC154_TX_POWER_0dBm); /* pads still held low through calibration */
#endif
#if ZC_PATH_DIAG
    lmac_isr = (void (*)(void))lmac154_getInterruptHandler();
    bflb_irq_attach(IRQ_M154, m154_isr_wrap, NULL);
#else
    bflb_irq_attach(IRQ_M154, (void (*)(int,void *))lmac154_getInterruptHandler(), NULL);
#endif
    bflb_irq_enable(IRQ_M154);
    lmac154_disableRx();
    lmac154_setTxDataRate(LMAC154_DATA_RATE_2M);
    lmac154_enableAutoRxDataRate();
    lmac154_disableHwAutoTxAck();
    lmac154_disableFrameTypeFiltering();
    lmac154_setRxAcceptPolicy(LMAC154_RX_ACCEPT_ALL);
    lmac154_enableRxPromiscuousMode(0, 0);
    /* First setup after init does not take effect at 2 Mbps (observed on rftest): apply twice. */
    k_busy_wait(2000);
    lmac154_setTxDataRate(LMAC154_DATA_RATE_2M);
    lmac154_enableAutoRxDataRate();

    esb_timer = bflb_device_get_by_name("timer0");
    bflb_irq_attach(IRQ_TIMER0, esb_timer_isr, NULL);
    bflb_irq_enable(IRQ_TIMER0);

    bflb_irq_enable(3); /* machine software interrupt: used by the RF library's calibration */
    evt_task_handle = xTaskCreateStatic(evt_task, "esb_evt", EVT_TASK_STACK_WORDS, NULL, configMAX_PRIORITIES - 1,
                                        evt_task_stack, &evt_task_tcb);
    radio_ready = true;
    LOG_INF("LMAC154 %s ready", lmac154_getLibVersion());
    return 0;
}

int esb_init(const struct esb_config *config)
{
    if (stopped) return -EBUSY;
    if (config == NULL) {
        return -EINVAL;
    }
    if (!radio_ready) {
        esb_bl702_radio_init();
    }
    unsigned int key = irq_lock();
    timer_stop();
    CLIC_INTIP_TIMER0 = 0;
    rx_on_pending = rx_off_pending = rx_off_after_tx = restore_listen = false;
    lmac154_disableRx();
    if (tx_in_flight) {
        lmac154_resetTx();
        tx_in_flight=false;
        recovering=true;
    }
    esb_cfg = *config;
#ifdef ZC_BOARD_PCB2
    pcb2_fem_radio(false);
#endif
    event_handler = config->event_handler;
    ack_handler = config->ack_handler;
    rx_metadata_handler = config->rx_metadata_handler;
    tx_capture_handler = config->tx_capture_handler;
    initialize_fifos();
#ifdef ZC_PRX
    memset(replies, 0, sizeof replies);
    memset(discovery_replies, 0, sizeof discovery_replies);
#endif
    memset(pids, 0, sizeof(pids));
    atomic_clear(&interrupt_flags);
    radio_apply_channel_power();
    esb_state = ESB_STATE_IDLE;
    irq_unlock(key);
    return 0;
}

int esb_suspend(void)
{
    if (stopped) return -EBUSY;
    if (esb_state == ESB_STATE_UNINITIALIZED) {
        return -EACCES;
    }
    unsigned int key = irq_lock();
    if (tx_in_flight) {
        lmac154_resetTx();
        tx_in_flight = false;
        recovering = true;
    }
    timer_stop();
    CLIC_INTIP_TIMER0 = 0;
    rx_on_pending = false;
    rx_off_pending = rx_off_after_tx = restore_listen = false;
    lmac154_disableRx();
#ifdef ZC_BOARD_PCB2
    pcb2_fem_radio(false);
#endif
    esb_state = ESB_STATE_IDLE;
    irq_unlock(key);
    return 0;
}

void esb_disable(void)
{
    if (stopped) return;
    if (esb_state == ESB_STATE_UNINITIALIZED) {
        return;
    }
    unsigned key=irq_lock();
    esb_suspend();
    esb_state = ESB_STATE_UNINITIALIZED;
    reset_fifos();
    atomic_clear(&interrupt_flags);
    event_handler=NULL;
    irq_unlock(key);
}

/*
 * Safety net: an ACK wait that outlives its window by far means the wait timer was lost. Treat it as
 * an ACK timeout so the PTX state machine cannot wedge (seen once at boot: state PTX_RX_ACK forever).
 */
static void ptx_unwedge(void)
{
    if (esb_state != ESB_STATE_PTX_RX_ACK || (uint32_t)zc_time_us() - tx_done_us < ESB_BL702_ACK_WAIT_US + 1000u) {
        return;
    }
    unsigned int key = irq_lock();
    if (esb_state == ESB_STATE_PTX_RX_ACK && (uint32_t)zc_time_us() - tx_done_us >= ESB_BL702_ACK_WAIT_US + 1000u) {
        ack_wedge_count++;
        ack_wedge_info = (rx_on_pending ? 1u : 0u) | (rx_off_pending ? 2u : 0u)
                         | (bflb_timer_get_compint_status(esb_timer, TIMER_COMP_ID_0) ? 4u : 0u)
                         | ((uint32_t)(*(volatile uint8_t *)(0x02800000 + 0x400 + IRQ_TIMER0)) << 8)
                         | ((uint32_t)CLIC_INTIP_TIMER0 << 16) | ((uint32_t)lmac154_getRFState() << 24);
        rx_on_pending = false;
        timer_stop();
        ptx_ack_failed();
    }
    irq_unlock(key);
}

bool esb_is_idle(void)
{
    ptx_unwedge();
    if (rx_off_pending && !k_is_in_isr()) {
        unsigned key = irq_lock();
        if (rx_off_pending && esb_state == ESB_STATE_IDLE && !tx_in_flight) {
            rx_off_pending = false;
            timer_stop();
            CLIC_INTIP_TIMER0 = 0;
            lmac154_disableRx();
        }
        irq_unlock(key);
    }
    if (rx_off_after_tx) {
        if ((uint32_t)zc_time_us() - tx_done_us < 2 * ESB_BL702_RX_OFF_AFTER_TX_US) return false;
        if (!k_is_in_isr()) { /* the compare match was lost: do the timer's work */
            unsigned key = irq_lock();
            if (rx_off_after_tx && esb_state == ESB_STATE_IDLE && !tx_in_flight) {
                rx_off_after_tx = false;
                timer_stop();
                CLIC_INTIP_TIMER0 = 0;
                lmac154_disableRx();
                esb_bl702_stats.rx_off_late++;
            }
            irq_unlock(key);
        }
    }
    /* A failed TX-done turns RX off from inside the MAC callback, where it does not stick, and the radio
     * may enter RX by itself afterwards as it does after a good frame. `recovering` only ends with the RF
     * idle, and a tracker alone with its receiver never hears the frame that would end that RX: it stayed
     * silent with every task alive, so no watchdog saw it. Turn RX off here, from task context.
     * Locked, like the two blocks above: callers that hold only the radio mutex can be preempted by the
     * planner's thread, which may end the recovery and start a frame in between. */
    if (recovering && !k_is_in_isr()) {
        unsigned key = irq_lock();
        if (recovering && !tx_in_flight && esb_state == ESB_STATE_IDLE) {
            if (lmac154_getRFState() == LMAC154_RF_STATE_RX) {
                lmac154_disableRx();
                esb_bl702_stats.recover_rx_off++;
            }
            if (lmac154_getRFState() == LMAC154_RF_STATE_IDLE &&
                !(*(volatile uint32_t *)0x4c000020 & 2) && /* no delayed HW_ERROR armed */
                !lmac_irq_pending()) recovering = false;
        }
        irq_unlock(key);
    }
    return !recovering && !tx_in_flight && !rx_off_after_tx && esb_state == ESB_STATE_IDLE;
}

int esb_write_payload(const struct esb_payload *p)
{
    if (!p || p->pipe >= CONFIG_ESB_PIPE_COUNT) return -EINVAL;
    if (!p->length || p->length > ZC_BODY_MAX) return -EMSGSIZE;
    if (!p->noack && (!p->pipe ? p->length != 8 : p->length < 2 || p->data[1]>=16 ||
        p->pipe!=1+p->data[1]%7)) return -EINVAL;
    unsigned key = irq_lock();
    int err = -EBUSY;
    if (!stopped && esb_cfg.mode == ESB_MODE_PTX && !queued && esb_is_idle()) {
        reliable.pipe = p->pipe;
        reliable.pid = ++pids[p->pipe] & 3;
        reliable.noack = p->noack;
        reliable.length = p->length;
        memcpy(reliable.data,p->data,p->length);
        queued = true;
        err = 0;
    }
    irq_unlock(key);
    return err;
}

int esb_get_rx_diagnostics(struct esb_rx_diagnostics *d)
{
    if (esb_state == ESB_STATE_UNINITIALIZED) {
        return -EACCES;
    }
    if (d == NULL) {
        return -EINVAL;
    }
    d->crc_failures = (uint32_t)atomic_get(&rx_crc_failures);
    d->rx_fifo_full = (uint32_t)atomic_get(&rx_fifo_full);
    d->invalid_payload_length = (uint32_t)atomic_get(&rx_invalid_payload_length);
    d->duplicates = (uint32_t)atomic_get(&rx_duplicates);
    return 0;
}

int esb_read_rx_payload(struct esb_payload *payload)
{
    if (esb_state == ESB_STATE_UNINITIALIZED) {
        return -EACCES;
    }
    if (payload == NULL) {
        return -EINVAL;
    }
    unsigned int key = irq_lock();
    if (atomic_get(&rx_fifo.count) == 0) {
        irq_unlock(key);
        return -ENODATA;
    }
    struct esb_payload *r = rx_fifo.payload[rx_fifo.front];
    payload->rx_ticks = r->rx_ticks;
    payload->tx_ref_ticks = r->tx_ref_ticks;
    payload->rx_context = r->rx_context;
    payload->rx_pose = r->rx_pose;
    payload->length = r->length;
    payload->pipe = r->pipe;
    payload->rssi = r->rssi;
    payload->pid = r->pid;
    payload->noack = r->noack;
    memcpy(payload->data, r->data, payload->length);
    if (++rx_fifo.front >= CONFIG_ESB_RX_FIFO_SIZE) {
        rx_fifo.front = 0;
    }
    atomic_dec(&rx_fifo.count);
    irq_unlock(key);
    return 0;
}

int esb_start_tx(void)
{
    ptx_unwedge();
    if (esb_state != ESB_STATE_IDLE) {
        return -EBUSY;
    }
    if (esb_cfg.mode != ESB_MODE_PTX) {
        return -EPERM;
    }
    if (!queued) {
        return -ENODATA;
    }
    unsigned int key = irq_lock();
    if (stopped || !esb_is_idle()) { irq_unlock(key); return -EBUSY; }
#ifdef ZC_BOARD_PCB2
    pcb2_fem_radio(true); /* PTX home beacons */
    if (!pcb2_fem_tx_ready()) { irq_unlock(key); return -EAGAIN; }
#endif
    int err = !queued || rx_off_pending || rx_on_pending ? -EBUSY : start_tx_transaction();
    if (!err) set_evt_interrupt();
    irq_unlock(key);
    return err;
}

int esb_start_rx(void)
{
    if (!esb_is_idle()) {
        return -EBUSY;
    }
    if (esb_cfg.mode == ESB_MODE_PTX) {
        return -EPERM;
    }
    unsigned int key = irq_lock();
    radio_apply_channel_power();
    if (recovering || stopped) { irq_unlock(key); return -EBUSY; }
#ifdef ZC_BOARD_PCB2
    pcb2_fem_radio(true); /* PRX, including pairing, PONG and OTA replies */
#endif
#ifdef ZC_PRX
    listen_watch = (struct prx_watch){.last_rx_us = (uint32_t)zc_time_us()};
#endif
    esb_state = ESB_STATE_PRX;
    lmac154_enableRx();
    irq_unlock(key);
    return 0;
}

int esb_stop_rx(void)
{
    if (esb_cfg.mode == ESB_MODE_PTX) {
        return -EPERM;
    }
    return esb_suspend();
}

uint8_t *esb_prx_broadcast_prepare(const struct esb_payload *payload)
{
    (void)payload;
    return NULL;
}

int esb_prx_broadcast_begin(void)
{
    return -ENOTSUP;
}

int esb_prx_broadcast_arm_event(uint32_t delay_us, uint32_t start_event)
{
    (void)delay_us;
    (void)start_event;
    return -ENOTSUP;
}

int esb_prx_broadcast_wait(uint32_t delay_us)
{
    (void)delay_us;
    return -ENOTSUP;
}

int esb_flush_tx(void)
{
    if (esb_state == ESB_STATE_UNINITIALIZED) {
        return -EACCES;
    }
    if (esb_state != ESB_STATE_IDLE && esb_cfg.mode == ESB_MODE_PTX) {
        return -EBUSY;
    }
    unsigned int key = irq_lock();
    queued = false;
    irq_unlock(key);
    return 0;
}

int esb_pop_tx(void)
{
    if (esb_state == ESB_STATE_UNINITIALIZED) {
        return -EACCES;
    }
    if (esb_state != ESB_STATE_IDLE) {
        return -EBUSY;
    }
    if (!queued) {
        return -ENODATA;
    }
    unsigned int key = irq_lock();
    queued = false;
    irq_unlock(key);
    return 0;
}

bool esb_tx_full(void)
{
    return queued;
}

int esb_flush_rx(void)
{
    if (esb_state == ESB_STATE_UNINITIALIZED) {
        return -EACCES;
    }
    unsigned int key = irq_lock();
    atomic_clear(&rx_fifo.count);
    rx_fifo.back = 0;
    rx_fifo.front = 0;
#ifdef ZC_PRX
    memset(replies, 0, sizeof replies);
    memset(discovery_replies, 0, sizeof discovery_replies);
#endif
    irq_unlock(key);
    return 0;
}

int esb_set_address_length(uint8_t length)
{
    return (length == 5) ? 0 : -EINVAL;
}

int esb_set_base_address_0(const uint8_t *addr)
{
    if (esb_state != ESB_STATE_IDLE) {
        return -EBUSY;
    }
    memcpy(esb_addr.base_addr_p0, addr, 4);
    return 0;
}

int esb_set_base_address_1(const uint8_t *addr)
{
    if (esb_state != ESB_STATE_IDLE) {
        return -EBUSY;
    }
    memcpy(esb_addr.base_addr_p1, addr, 4);
    return 0;
}

int esb_set_prefixes(const uint8_t *prefixes, uint8_t num_pipes)
{
    if (esb_state != ESB_STATE_IDLE) {
        return -EBUSY;
    }
    if (num_pipes > 8 || num_pipes > CONFIG_ESB_PIPE_COUNT) {
        return -EINVAL;
    }
    memcpy(esb_addr.pipe_prefixes, prefixes, num_pipes);
    esb_addr.num_pipes = num_pipes;
    esb_addr.rx_pipes_enabled = (uint8_t)BIT_MASK(num_pipes);
    return 0;
}

int esb_update_prefix(uint8_t pipe, uint8_t prefix)
{
    if (esb_state != ESB_STATE_IDLE) {
        return -EBUSY;
    }
    if (pipe >= CONFIG_ESB_PIPE_COUNT) {
        return -EINVAL;
    }
    esb_addr.pipe_prefixes[pipe] = prefix;
    return 0;
}

int esb_enable_pipes(uint8_t enable_mask)
{
    if (esb_state != ESB_STATE_IDLE) {
        return -EBUSY;
    }
    esb_addr.rx_pipes_enabled = enable_mask;
    return 0;
}

int esb_set_rf_channel(uint32_t channel)
{
    if (stopped) return -EBUSY;
    if (esb_state != ESB_STATE_IDLE && esb_state != ESB_STATE_UNINITIALIZED) {
        return -EBUSY;
    }
    if (channel > 100) {
        return -EINVAL;
    }
    esb_addr.rf_channel = channel;
    if (radio_ready) {
        lmac154_setChannel((lmac154_channel_t)lmac_channel_from_esb(channel));
    }
    return 0;
}

int esb_get_rf_channel(uint32_t *channel)
{
    if (channel == NULL) {
        return -EINVAL;
    }
    *channel = esb_addr.rf_channel;
    return 0;
}

int esb_set_tx_power(int8_t tx_output_power)
{
    if (stopped) return -EBUSY;
    esb_cfg.tx_output_power = tx_output_power;
    if (radio_ready) {
        radio_apply_channel_power();
    }
    return 0;
}

int esb_set_retransmit_delay(uint16_t delay)
{
    esb_cfg.retransmit_delay = delay;
    return 0;
}

int esb_set_retransmit_count(uint16_t count)
{
    esb_cfg.retransmit_count = count;
    return 0;
}

int esb_set_bitrate(enum esb_bitrate bitrate)
{
    esb_cfg.bitrate = bitrate;
    return 0;
}

int esb_reuse_pid(uint8_t pipe)
{
    if (pipe >= CONFIG_ESB_PIPE_COUNT) {
        return -EINVAL;
    }
    pids[pipe] = (pids[pipe] + PID_MAX) % (PID_MAX + 1);
    return 0;
}

#ifndef ZC_PRX
#ifdef ZC_BOARD_BL702S
/* The connection owner wakes up to a frame before PING. Switch here
 * while idle, outside the narrow trigger window. The final transaction
 * check still covers contention, discovery and unscheduled transfers. */
void zc_power_prepare_ping(void)
{
    unsigned key = irq_lock();
    data_power_until = 0;
    if (data_power_low && !stopped && !queued && esb_cfg.mode == ESB_MODE_PTX &&
        esb_is_idle() && !rx_on_pending && !rx_off_pending &&
        lmac154_getRFState() == LMAC154_RF_STATE_IDLE) {
        select_power(false);
#if ZC_DIAGNOSTICS
        ++power_early;
#endif
    }
    irq_unlock(key);
}
#endif
/* The single connection producer stages separately from reliable TX. */
int zc_radio_stage(uint8_t pipe, const uint8_t *body, uint8_t n)
{
    if (tx_in_flight && esb_state == ESB_STATE_PTX_TX && !current_payload) return -EBUSY;
    build_header(planned, pipe, (pids[pipe]+1)&3, 0);
    memcpy(planned + ZC_HDR, body, n);
    return 0;
}

/* Caller excludes ISR/lifecycle changes through triggerTx. */
int zc_radio_kick(uint8_t pipe, uint8_t n, uint32_t latest)
{
    if (stopped || !esb_is_idle() || rx_on_pending || rx_off_pending || queued ||
        esb_cfg.mode != ESB_MODE_PTX) return -EBUSY;
    /* Idle PTX has nothing to listen for. The timer normally turned this RX off (ptx_rx_off_after_tx);
     * this is for an RX that came on later than the timer, or after a failed frame. A frame that was
     * arriving at that moment has its event pending: let it be served first. */
    if (lmac154_getRFState() == LMAC154_RF_STATE_RX) {
        lmac154_disableRx();
        esb_bl702_stats.rx_off_at_kick++;
        if (lmac_irq_pending()) return -EBUSY;
    }
    if (lmac154_getRFState() != LMAC154_RF_STATE_IDLE) return -EBUSY;
    /* Same three readiness bits polled by this SDK's LMAC154_TX_TRIGGER.
     * Refuse a known stall before entering the serialized vendor function. */
    extern volatile uint32_t lmac154_tx_hw_error_cnt;
    uint32_t errors = lmac154_tx_hw_error_cnt;
    volatile const uint32_t *mac = (volatile const uint32_t *)0x4c000000;
    if ((mac[0xe4/4] & (1u<<18)) || (mac[0xb0/4] & (1u<<11)) ||
        (mac[0xbc/4] & 0x7ff) != 1) return -EBUSY;
#ifdef ZC_BOARD_BL702S
    /* Preserve full power for OTA, events and private control. Account
     * for the switch before the final deadline check. */
    bool data = planned[ZC_HDR] <= 7 || planned[ZC_HDR] == 0xfe;
    select_power(data && esb_cfg.tx_output_power == 14 && data_power_until &&
                 zc_time_us() < data_power_until);
#endif
    uint32_t kick=(uint32_t)zc_time_us();
    if ((int32_t)(kick-latest) > 0) return -EAGAIN;
    current_payload = NULL;
    pids[pipe] = planned[2] & 3;
    esb_state = ESB_STATE_PTX_TX;
#if ZC_PATH_DIAG
    radio_tx(planned, ZC_HDR + n);
#else
    tx_call_us=kick;
    tx_in_flight=true;
    rx_off_after_tx = false;
    lmac154_triggerTx(planned, ZC_HDR+n, 0);
#endif
    set_evt_interrupt();
    /* triggerTx is void. Its sole no-start path increments this library
     * counter and schedules HW_ERROR. Leave the driver busy for that event. */
    if (errors != lmac154_tx_hw_error_cnt) return -EBUSY;
#ifdef ZC_BOARD_BL702S
    if (data) {
        if (data_power_low) ++power_reduced_frames;
        else ++power_full_frames;
    }
#endif
    return 0;
}
int zc_driver_stop(uint8_t pipe, uint8_t *rf, uint8_t addr[5])
{
    if (!radio_ready || stopped || evt_servicing || !esb_is_idle() || atomic_get(&interrupt_flags) || atomic_get(&rx_fifo.count) ||
        queued || rx_on_pending || rx_off_pending || rx_off_after_tx) return -EBUSY;
    timer_stop();
    CLIC_INTIP_TIMER0 = 0;
    lmac154_disableRx();
    if (lmac154_getRFState() != LMAC154_RF_STATE_IDLE || lmac_irq_pending()) return -EBUSY;
    bflb_irq_disable(IRQ_TIMER0);
    bflb_irq_disable(IRQ_M154);
    *rf = lmac_channel_from_esb(esb_addr.rf_channel);
    addr[0] = esb_addr.pipe_prefixes[pipe];
    memcpy(addr+1, pipe_base(pipe), 4);
    stopped = true;
    return 0;
}
void zc_driver_resume(void)
{
    if (!stopped) return;
    stopped = false;
    bflb_irq_enable(IRQ_M154);
    bflb_irq_enable(IRQ_TIMER0);
}
#endif
