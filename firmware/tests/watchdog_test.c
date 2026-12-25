/* cc -std=c11 -Wall -Wextra -Werror -Ifirmware/platform/include [-DZC_WD_TRACKER] firmware/tests/watchdog_test.c */
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stddef.h>
#define ZC_WD_HOST_TEST 1
#define DT_NODE_HAS_PROP(node, prop) 1
static uint32_t clock_us, last_reload, period, reloads;
static bool running;
static uint32_t now_us(void) { return clock_us; }
static unsigned long zc_atomic_lock(void) { return 0; }
static void zc_atomic_unlock(unsigned long key) { (void)key; }
static void hw_arm(void) { running = true; period = 30000000u; last_reload = clock_us; }
static void hw_stop(void) { running = false; }
static void hw_reload(void) { reloads++; last_reload = clock_us; }
static bool hw_reset_due(void) { return running && clock_us - last_reload >= period; }
static uint32_t crc32_ieee(const uint8_t *p, size_t n)
{
    uint32_t crc = ~0u;
    while (n--) {
        crc ^= *p++;
        for (unsigned b = 0; b < 8; b++) crc = (crc >> 1) ^ ((0u - (crc & 1)) & 0xedb88320u);
    }
    return ~crc;
}
#include "../zcompat/src/zc_watchdog.c"

static void reset_cpu(void)
{
    /* BSS resets; ordinary OCRAM record may not. Start near timer wrap. */
    clock_us = UINT32_MAX - 250000;
    fresh = waiting = seen = reloads = 0;
    stage = COLD;
    last_fault = -1;
    zc_wd_arm();
}

static void local_round(int skip)
{
    for (unsigned i = 0; i < CHANNELS; i++)
        if (i != (unsigned)skip && (active & WD_BIT(i))) zc_wd_check(i);
    poll_channels();
    clock_us += 250000;
}

int main(void)
{
    memset(&record, 0x71, sizeof(record));
    reset_cpu();
    assert(zc_wd_last_channel() == -1 && zc_wd_takeover() < 0);
    for (int i = 0; i < 120; i++) local_round(ZW_EVT);
    assert(!reloads && hw_reset_due()); /* Never-registered expected task. */
    poll_channels();
    assert(stage == FATAL && record.channel == ZW_EVT);
    zc_wd_arm();
    assert(stage == FATAL && hw_reset_due());
    reset_cpu();
    assert(zc_wd_last_channel() == ZW_EVT);
#ifdef ZC_WD_TRACKER
    assert((active & WD_BIT(ZW_BUTTON)) && (active & WD_BIT(ZW_SCAN)));
    watchdog_scan_begin();
    watchdog_scan_done(false);
    assert(!(active & (WD_BIT(ZW_SCAN) | WD_BIT(ZW_SENSOR) | WD_BIT(ZW_CAL))));
#endif
    /* No RF frames, no USB host, no sensor samples. Only local service. */
    for (int i = 0; i < 140; i++) local_round(-1);
    assert(stage == RUN && reloads == 140 && !hw_reset_due());
    poll_channels();
    assert(reloads == 140); /* A poll cannot reuse the preceding round. */
#ifdef ZC_WD_TRACKER
    watchdog_scan_begin();
    assert(active & WD_BIT(ZW_SCAN));
    watchdog_scan_done(true);
    assert((active & WD_BIT(ZW_SENSOR)) && (active & WD_BIT(ZW_CAL)));
    assert(zc_wd_takeover() < 0); /* First sensor pass is still missing. */
    local_round(-1);
    zc_wd_sensor_stopped(true);
    assert(!(active & WD_BIT(ZW_SENSOR)));
    zc_wd_sensor_stopped(false);
    assert(zc_wd_takeover() < 0);
    local_round(-1);
    assert(zc_wd_wait(ZW_CAL, 20001) < 0);
    assert(zc_wd_wait(ZW_CAL, 20000) == 0);
    for (int i = 0; i < 60; i++) local_round(ZW_CAL);
    assert(!hw_reset_due() && zc_wd_wait(ZW_CAL, 20000) < 0);
    zc_wd_check(ZW_CAL); /* Fit completed, including algorithm timeout. */
    assert(zc_wd_wait(ZW_CAL, 500) == 0);
    clock_us += 500000;
    zc_wd_check(ZW_CAL); /* Late check before the next poll must latch. */
    assert(stage == FATAL && zc_wd_takeover() < 0);
    zc_wd_planned_off();
    assert(running);
    poll_channels();
    record.crc ^= 1;
    reset_cpu();
    assert(zc_wd_last_channel() == -1);
    watchdog_scan_done(false);
#else
    assert((active & WD_BIT(ZW_ROSTER)) && (active & WD_BIT(ZW_TDMA)));
    for (int i = 0; i < 19; i++) local_round(ZW_ROSTER);
    local_round(-1); /* A 5 s idle roster cadence is healthy. */
    assert(zc_wd_takeover() == 0);
    reset_cpu();
#endif
    local_round(-1);
    unsigned before = reloads;
    /* Stop EVT but keep the supervisor current. A handoff on the deadline
     * must not change the physical period, reload, or transfer ownership. */
    while ((int32_t)(clock_us - due[ZW_EVT]) < 0) local_round(ZW_EVT);
    assert(zc_wd_takeover() < 0 && stage == RUN && period == 30000000 && reloads == before);
    assert(zc_wd_wait(ZW_EVT, 1000) < 0 && stage == FATAL);
    clock_us += 30000000; /* No scheduler, hence no reload. */
    assert(reloads == before && hw_reset_due());
    reset_cpu();
#ifdef ZC_WD_TRACKER
    watchdog_scan_done(false);
#endif
    local_round(-1);
    assert(zc_wd_takeover() == 0 && period == 30000000 && running);
    before = reloads;
    local_round(-1);
    zc_wd_planned_off();
    assert(reloads == before && running && zc_wd_takeover() < 0);
    reset_cpu();
    zc_wd_planned_off();
    zc_wd_arm();
    assert(!running && zc_wd_takeover() < 0);
    return 0;
}
