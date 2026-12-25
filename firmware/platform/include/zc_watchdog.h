#ifndef ZC_WATCHDOG_H
#define ZC_WATCHDOG_H

#include <stdbool.h>
#include <stdint.h>

#ifndef ZC_WATCHDOG
#define ZC_WATCHDOG 1
#endif
#ifndef ZC_NO_PEER_SHUTDOWN
#define ZC_NO_PEER_SHUTDOWN 1
#endif

enum zc_wd_ch { ZW_SENSOR, ZW_SCAN, ZW_CAL, ZW_CONN, ZW_ESB, ZW_EVT, ZW_POWER, ZW_BUTTON, ZW_ROSTER, ZW_TDMA };

void zc_wd_arm(void);
/* Task context. Report a completed local pass even on idle or timeout. */
void zc_wd_check(enum zc_wd_ch ch);
/* One bounded operation after a check. Cannot be renewed until completion. */
int zc_wd_wait(enum zc_wd_ch ch, uint32_t max_ms);
void watchdog_scan_begin(void);
void watchdog_scan_done(bool present);
void zc_wd_sensor_stopped(bool stopped);
/* Only the owner of a successfully stopped radio may call this. */
void zc_wd_radio_stopped(bool stopped);
int zc_wd_takeover(void);
void zc_wd_planned_off(void);
/* Prior local deadline miss, or -1 if no valid record survived. Diagnostic only. */
int zc_wd_last_channel(void);
#endif
