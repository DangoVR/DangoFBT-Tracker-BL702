#include "zc_watchdog.h"
#include <errno.h>
#include <string.h>

/* boot2 owns retained RAM. Ordinary OCRAM may or may not survive a reset. */
#ifdef ZC_WD_HOST_TEST
#define WD_RECORD_ATTR
#else
#define WD_RECORD_ATTR __attribute__((section(".noinit_data.zc_wd_record"), aligned(4), used))
#endif
static struct {
    uint32_t magic;
    uint8_t version, reason, stage, channel, unused[52];
    uint32_t crc;
} record WD_RECORD_ATTR;
_Static_assert(sizeof(record) == 64, "record layout");

#if ZC_WATCHDOG && !defined(ZC_BOOT_GUARD)
/* One hardware period from arm to reset (RC32K runs up to ~0.75 % fast). It
 * only matters if the supervisor itself stops. WMR is never changed, so it is
 * never lowered while the counter may still be above the new value. */
#define HW_PERIOD_S 30
#ifndef ZC_WD_HOST_TEST
#include <zephyr/kernel.h>
#include <zephyr/sys/crc.h>
#include "bflb_wdg.h"
#include <risc-v/e24/clic.h>

/* All intervals are short; a single load of MTIME low avoids a 64-bit read. */
static inline uint32_t now_us(void) { return *(volatile uint32_t *)(CLIC_CTRL_BASE + CLIC_MTIME_OFFSET); }
static struct bflb_device_s *wdg;
static void hw_arm(void)
{
    struct bflb_wdg_config_s cfg = { .clock_source = WDG_CLKSRC_32K, .clock_div = 31,
                                    .comp_val = HW_PERIOD_S * 1024, .mode = WDG_MODE_RESET };
    wdg = bflb_device_get_by_name(BFLB_NAME_WDT);
    /* Before scheduler/radio startup. init updates only WDT fields in the
     * shared timer block. Never reinitialize the clock while TIMER0/1 run. */
    bflb_wdg_init(wdg, &cfg);
    bflb_wdg_start(wdg);
}
static void hw_reload(void) { bflb_wdg_reset_countervalue(wdg); }
static void hw_stop(void) { bflb_wdg_stop(wdg); }
#endif

#define CHANNELS (ZW_TDMA + 1)
#define WD_BIT(ch) (1u << (ch))
#define WD_MAGIC 0x4457435au
/* Generous per-channel deadlines (upstream used 10 s): a false reset costs a
 * dropout on a board without a debug port, a late one only delays recovery.
 * ESB, power and button can legitimately wait on the 10 s sensor lifecycle lock. */
static const uint16_t timeout_ms[CHANNELS] = {
    [ZW_SENSOR]=10000, [ZW_SCAN]=12000, [ZW_CAL]=12000, [ZW_CONN]=10000,
    [ZW_ESB]=14000, [ZW_EVT]=3000, [ZW_POWER]=14000, [ZW_BUTTON]=14000,
    [ZW_ROSTER]=10000, [ZW_TDMA]=10000,
};
static enum { COLD, START, RUN, WORKER, FATAL, OFF } stage;
static uint16_t active, fresh, waiting, seen;
static uint32_t due[CHANNELS], last_poll;
static int8_t last_fault = -1;
static uint8_t fault_ch, fault_stage;

static bool expired(unsigned ch, uint32_t now)
{
    if ((int32_t)(now - due[ch]) < 0) return false;
    fault_stage = stage;
    fault_ch = ch;
    stage = FATAL;
    return true;
}

void zc_wd_check(enum zc_wd_ch ch)
{
    if ((unsigned)ch >= CHANNELS) return;
    unsigned long k = zc_atomic_lock();
    unsigned bit = WD_BIT(ch);
    if ((stage == START || stage == RUN) && (active & bit)) {
        uint32_t now = now_us();
        /* Do not let a tardy check race the next supervisor poll. */
        if (!expired(ch, now)) {
            due[ch] = now + timeout_ms[ch] * 1000u;
            fresh |= bit;
            seen |= bit;
            waiting &= ~bit;
        }
    }
    zc_atomic_unlock(k);
}

int zc_wd_wait(enum zc_wd_ch ch, uint32_t max_ms)
{
    if ((unsigned)ch >= CHANNELS || !max_ms || max_ms > 20000) return -EINVAL;
    unsigned long k = zc_atomic_lock();
    unsigned bit = WD_BIT(ch);
    int rc = -EBUSY;
    if ((stage == RUN || stage == START) && (active & seen & bit) && !(waiting & bit)) {
        uint32_t now = now_us();
        if (!expired(ch, now)) {
            waiting |= bit;
            due[ch] = now + max_ms * 1000u;
            rc = 0;
        }
    }
    zc_atomic_unlock(k);
    return rc;
}

/* A real transition discards prior progress. Repeating one is a no-op,
 * never a way to advance a deadline. Caller holds the IRQ mask. */
static void set_active(enum zc_wd_ch ch, bool on, uint32_t now)
{
    unsigned bit = WD_BIT(ch);
    if ((stage != START && stage != RUN) || !!(active & bit) == on) return;
    if (on) {
        active |= bit;
        due[ch] = now + timeout_ms[ch] * 1000u;
    } else if (!expired(ch, now)) {
        active &= ~bit;
    }
    fresh &= ~bit;
    seen &= ~bit;
    waiting &= ~bit;
}

void watchdog_scan_begin(void)
{
    unsigned long k = zc_atomic_lock();
    uint32_t now = now_us();
    set_active(ZW_SCAN, true, now);
    set_active(ZW_SENSOR, false, now);
    zc_atomic_unlock(k);
}

void watchdog_scan_done(bool present)
{
    unsigned long k = zc_atomic_lock();
    if (active & WD_BIT(ZW_SCAN)) {
        uint32_t now = now_us();
        set_active(ZW_SCAN, false, now);
        set_active(ZW_SENSOR, present, now);
        set_active(ZW_CAL, present, now);
    }
    zc_atomic_unlock(k);
}

void zc_wd_sensor_stopped(bool stopped)
{
    unsigned long k = zc_atomic_lock();
    if (active & WD_BIT(ZW_CAL)) set_active(ZW_SENSOR, !stopped, now_us());
    zc_atomic_unlock(k);
}

void zc_wd_radio_stopped(bool stopped)
{
    unsigned long k = zc_atomic_lock();
    uint32_t now = now_us();
    set_active(ZW_EVT, !stopped, now);
#ifdef ZC_WD_TRACKER
    set_active(ZW_ESB, !stopped, now);
#else
    set_active(ZW_ROSTER, !stopped, now);
    set_active(ZW_TDMA, !stopped, now);
#endif
    zc_atomic_unlock(k);
}

static int overdue(uint32_t now)
{
    for (unsigned i = 0; i < CHANNELS; ++i)
        if ((active & WD_BIT(i)) && (int32_t)(now - due[i]) >= 0) return i;
    return -1;
}

static void poll_channels(void)
{
    unsigned long k = zc_atomic_lock();
    uint32_t now = now_us();
    if (stage == START || stage == RUN) {
        int ch = overdue(now);
        if (ch >= 0) (void)expired(ch, now);
    }
    if (stage == START || stage == RUN) {
        last_poll = now;
        if (active && !(active & ~(fresh | waiting))) {
            hw_reload(); /* Sole RUN feed site, only the supervisor executes it. */
            stage = RUN;
            fresh = 0;
        }
    }
    bool save = stage == FATAL && record.magic != WD_MAGIC;
    zc_atomic_unlock(k);
    /* No printing. A stopped scheduler may lose this note. */
    if (save) {
        memset(&record, 0, sizeof(record));
        record.magic = WD_MAGIC;
        record.version = 1;
        record.reason = 1;
        record.stage = fault_stage;
        record.channel = fault_ch;
        record.crc = crc32_ieee((const uint8_t *)&record, sizeof(record)-4);
    }
}

#ifndef ZC_WD_HOST_TEST
static StaticTask_t supervisor_tcb;
static StackType_t supervisor_stack[160];
static void supervisor(void *arg)
{
    (void)arg;
    for (;;) {
        poll_channels();
        vTaskDelay(pdMS_TO_TICKS(250));
    }
}
#endif

void zc_wd_arm(void)
{
    unsigned long k = zc_atomic_lock();
    if (stage != COLD) {
        zc_atomic_unlock(k);
        return;
    }
    hw_arm();
    stage = START;
    active = WD_BIT(ZW_EVT);
#ifdef ZC_WD_TRACKER
    active |= WD_BIT(ZW_CONN) | WD_BIT(ZW_ESB) | WD_BIT(ZW_POWER) | WD_BIT(ZW_SCAN);
#if DT_NODE_HAS_PROP(DT_ALIAS(sw0), gpios)
    active |= WD_BIT(ZW_BUTTON);
#endif
#else
    active |= WD_BIT(ZW_ROSTER) | WD_BIT(ZW_TDMA);
#endif
    uint32_t now = now_us();
    for (unsigned i = 0; i < CHANNELS; ++i) due[i] = now + 30000000u;
    zc_atomic_unlock(k);
    if (record.magic == WD_MAGIC && record.version == 1 && record.reason == 1 &&
        (record.stage == START || record.stage == RUN) && record.channel < CHANNELS &&
        record.crc == crc32_ieee((const uint8_t *)&record, sizeof(record)-4)) last_fault = record.channel;
    record.magic = 0;
#ifndef ZC_WD_HOST_TEST
    xTaskCreateStatic(supervisor, "wd", ARRAY_SIZE(supervisor_stack), NULL, 28, supervisor_stack, &supervisor_tcb);
#endif
}

int zc_wd_last_channel(void) { return last_fault; }

int zc_wd_takeover(void)
{
    unsigned long k = zc_atomic_lock();
    int rc = -EBUSY;
    uint32_t now = now_us();
    if (stage == RUN && now - last_poll < 750000u && overdue(now) < 0 && !(active & ~seen)) {
        /* WDT remains enabled throughout; the worker reloads it on progress. */
        hw_reload();
        stage = WORKER;
        rc = 0;
    }
    zc_atomic_unlock(k);
    return rc;
}

void zc_wd_planned_off(void)
{
    unsigned long k = zc_atomic_lock();
    if ((stage == RUN || stage == START) && overdue(now_us()) < 0) {
        hw_stop();
        stage = OFF;
    }
    zc_atomic_unlock(k);
}
#else /* Explicitly disabled, or the separate USB bring-up guard owns the WDT. */
void zc_wd_arm(void) {}
void zc_wd_check(enum zc_wd_ch ch) { (void)ch; }
int zc_wd_wait(enum zc_wd_ch ch, uint32_t ms) { (void)ch; (void)ms; return -ENODEV; }
void watchdog_scan_begin(void) {}
void watchdog_scan_done(bool present) { (void)present; }
void zc_wd_sensor_stopped(bool stopped) { (void)stopped; }
void zc_wd_radio_stopped(bool stopped) { (void)stopped; }
int zc_wd_last_channel(void) { return -1; }
int zc_wd_takeover(void) { return -ENODEV; }
void zc_wd_planned_off(void) {}
#endif
