/* Receiver boot policy. Console overrides last until the next restart. */
#pragma once
#include <stdbool.h>
#include <stdint.h>
#include "zc_serial.h"

#define ZC_LINK_DEFAULT_RATE 120
#define ZC_LINK_DEFAULT_AUTO_POWER true

/* An idle Tracker Console has session 0 and no input in flight. Its index
 * otherwise fits in seven bits. Older receivers ignore the index at open.
 * An active console, channel probe, OTA or TDMA update always takes priority. */
enum {
    ZC_POWER_CAP = 0xa5,
    ZC_POWER_PONG = 0x7d,
    ZC_POWER_DBM = 10,
    /* End the lease a few data slots before the next ~1 s PING.
     * The BL702S gain change can take 120 us. Putting that on the
     * 380 us PING path can exceed its 488 us launch deadline. */
    ZC_POWER_LEASE_US = 960000,
};

static inline bool zc_power_capable(const uint8_t ping[4])
{
    return ping[0] == ZC_SERIAL_MAGIC && ping[2] == 0 && ping[3] == ZC_POWER_CAP;
}

static inline bool zc_power_granted(const uint8_t field[4], uint8_t epoch)
{
    return field[0] == ZC_POWER_CAP && field[1] == epoch &&
           field[2] == ZC_POWER_DBM && field[3] == 0;
}

/* One window of uplink data per tracker between eligible PINGs. RSSI
 * uses the driver's positive magnitude. Any gap cancels a clean window. */
struct zc_power_window {
    uint32_t last_ms, start_ms;
    uint8_t count, worst, clean;
    bool impaired;
};

static inline void zc_power_sample(struct zc_power_window *w, uint32_t now,
                                   int rssi, int sequence_result)
{
    if (now - w->last_ms > 300) {
        *w = (struct zc_power_window){0};
    }
    if (!w->count) w->start_ms = now;
    w->last_ms = now;
    if (w->count < 255) ++w->count;
    if (rssi <= 0 || rssi > 127 || sequence_result != 0) w->impaired = true;
    if (rssi > w->worst) w->worst = (uint8_t)rssi;
}

/* Admit after three clean, strong windows. Allow 8 dB of hysteresis
 * while at +10 dBm. Conservative bench thresholds, no RSSI calibration. */
static inline bool zc_power_offer(struct zc_power_window *w, uint32_t now)
{
    const unsigned limit = w->clean == 3 ? 58 : 50;
    bool good = w->count >= 8 && !w->impaired && w->worst <= limit &&
                now - w->last_ms <= 300 && now - w->start_ms >= 650 &&
                now - w->start_ms <= 1300;
    unsigned clean = good ? (w->clean < 3 ? w->clean + 1 : 3) : 0;
    *w = (struct zc_power_window){.last_ms = w->last_ms, .clean = clean};
    return clean == 3;
}

/* Full 72-byte payload capacity needs 27 ticks. Keep the current loss
 * ladder, test layout, larger rosters and baseline rate unchanged. */
static inline uint8_t zc_rate_ticks(unsigned members, unsigned target,
                                    unsigned loss_level, uint8_t baseline)
{
    if (!members || members > 6 || loss_level || (target != 120 && target != 150))
        return baseline;
    /* Leave room for the 72-tick PING exchange once per second. At
     * these widths the guard consumes up to three data opportunities.
     * Six 36-tick slots otherwise leave only 149.69 opportunities/s. */
    unsigned ticks = (32768u / (members * (target + 3u))) & ~1u;
    return ticks < baseline && ticks >= 28 ? (uint8_t)ticks : baseline;
}

#ifdef ZC_BOARD_BL702S
void zc_power_allow(bool allowed);
void zc_power_prepare_ping(void);
void zc_power_report(void);
#endif
#ifdef ZC_ROLE_RECEIVER
void zc_link_command(const char *setting, const char *value);
#endif
