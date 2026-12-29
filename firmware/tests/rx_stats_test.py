"""Compile the receiver's RX and monitor paths without the radio or scheduler."""
from pathlib import Path
import subprocess
import tempfile

port = Path(__file__).resolve().parents[1]
source = (port / 'fork/receiver/src/connection/esb.c').read_text()


def section(start, end, *, after=''):
    a = source.index(start, source.index(after))
    return source[a:source.index(end, a)]


model = r'''
#include <assert.h>
#include <stdio.h>
#include <zephyr/sys/util.h>
#include "zc_link.h"
#define MAX_TRACKERS 16
#define LOG_DBG(...)
#define LOG_WRN(...)
static char log_line[512];
#define LOG_INF(...) snprintf(log_line, sizeof(log_line), __VA_ARGS__)
static unsigned locks, locked_reads, policy_ticks;
static uint64_t clock_ms;
static unsigned irq_lock(void) { return locks++; }
static void irq_unlock(unsigned key) { assert(locks == key + 1); locks = key; }
static int64_t k_uptime_get(void) { locked_reads += !!locks; return clock_ms; }
''' + section('#if ZC_DIAGNOSTICS ||', 'static bool adaptive_tx') + section(
    'static uint32_t decision_ready_mask;', 'void esb_auto_loss_fence(') + section(
    'static void decision_accept(', 'void esb_auto_loss_invalidate(') + section(
    '#define STATS_PRINT_INTERVAL_MS', '// Statistics display control') + section(
    '#ifdef RX_TPS_STATS', 'static void esb_stats_thread(void)', after='static inline int esb_find_tracker(') + r'''
#define k_spinlock_key_t unsigned
#define k_spin_lock(p) irq_lock()
#define k_spin_unlock(p, k) irq_unlock(k)
#define k_mutex_lock(...)
#define k_mutex_unlock(...)
#define tdma_shadow_update(...)
#define tdma_recalculate(...)
#define tdma_loss_controller_tick(t) do { assert((uint64_t)(t) == clock_ms); policy_ticks++; } while (0)
#define test_all_reconcile(...)
#define esb_get_stats_detailed_enabled() false
static uint64_t last_tps_print_time, stats_detailed_end_time;
static bool stats_detailed_enabled;
static void monitor(uint64_t now) {
''' + section('#ifdef RX_TPS_STATS', 'zc_wd_check(ZW_TDMA);', after='next_monitor_time = (int64_t)now') + r'''
}
#ifdef CONFIG_TDMA_DIAGNOSTICS
#define PING_TIMEOUT_MS 5000
#define atomic_get(p) 0
#define hid_get_current_tps() 0U
#define hid_get_total_drop_count() 0U
static unsigned stored_trackers, tdma_dynamic_active_count, tdma_active_mask, tdma_dynamic_slot_ticks;
static unsigned tdma_config_epoch, tdma_cap_level, tdma_loss_last_permille, tdma_loss_trigger_streak_ticks;
static unsigned tdma_loss_recover_streak_ticks, tdma_loss_probe_streak_ticks;
static long long tdma_last_loss_step_ms;
''' + section('#ifndef TDMA_CAP_LADDER', '#define TDMA_LOSS_TRIGGER_PERMILLE') + section(
    '#define TDMA_SYNC_EXTRAP_MAX_TICKS', '#define PING_CLEAN_REACQUIRE_STREAK') + section(
    '#define RX_PHASE_MIN_TICKS', '/* Full slot reset') + section(
    'static void tdma_check_slot(', '\n#endif\n\nstatic void esb_stats_thread') + section(
    'void esb_print_health_snapshot(void)', 'LOG_INF("HEALTH observed=') + r'''
    (void)pending_join_mask;
    (void)observed_mask;
}
#endif
int main(void) {
    struct packet_stats *s = &tracker_slots[0].stats;
    clock_ms = 1;
    for (int i = 0; i < 120; ++i) assert(check_packet_sequence(0, i) == 0);
    clock_ms = 999;
    assert(check_packet_sequence(0, 119) == 4 && s->last_packet_time == 1);
    clock_ms = 1001;
    assert(check_packet_sequence(0, 121) == 1);
    monitor(1000); /* Monitor was preempted between its wakeup and the RX rollover. */
    assert(s->last_packet_time == 1001 && s->total_received == 121 && s->total_gaps == 1);
    assert(tracker_slots[0].decision_received == 120 && tracker_slots[0].decision_gaps == 1);
    assert(policy_ticks == 1 && !locks);
#if ZC_DIAGNOSTICS
    assert(locked_reads == 122 && s->current_tps == 120 && s->packets_in_last_second == 1);
    assert(s->last_tps_time == 1001 && !tracker_slots[1].stats.last_tps_time);
    monitor(clock_ms = 2001);
    assert(s->current_tps == 1 && !s->packets_in_last_second);
    monitor(clock_ms = 3001);
    assert(!s->current_tps && policy_ticks == 3);
    clock_ms = UINT32_MAX - 500;
    assert(check_packet_sequence(1, 0) == 0);
    monitor(clock_ms += 1000);
    assert(tracker_slots[1].stats.current_tps == 1);
    *s = (struct packet_stats){ .total_received = UINT32_MAX, .total_gaps = UINT32_MAX,
                               .duplicate_packets = UINT32_MAX, .out_of_order = UINT32_MAX };
    print_tracker_stats(0);
    assert(strstr(log_line, "EstLoss=50.0%") && strstr(log_line, "Dup=33.3%, OOO=33.3%"));
#else
    assert(!locked_reads && sizeof(*s) == 40);
#endif
#ifdef CONFIG_TDMA_DIAGNOSTICS
    tracker_slots[1].stats.total_gaps = 3;
    esb_print_health_snapshot();
    assert(strstr(log_line, "recv=4294967296 gaps=4294967298 "));
    tracker_slots[0].tdma_config_packed = (2U << 16) | (20U << 8);
    tdma_check_slot(0, 1, 50);
    assert(tracker_diags[0].stats.phase_ema_q8 == -9 * 256);
    tdma_check_slot(0, 9, 50);
    assert(tracker_diags[0].stats.phase_ema_q8 == -8 * 256);
#endif
    assert(!locks);
}
'''

with tempfile.TemporaryDirectory() as tmp:
    test = Path(tmp) / 'stats.c'
    exe = Path(tmp) / 'stats'
    test.write_text(model)
    for flags in (['-DZC_DIAGNOSTICS=0'], ['-DZC_DIAGNOSTICS=1'],
                  ['-DZC_DIAGNOSTICS=1', '-DCONFIG_TDMA_DIAGNOSTICS=1']):
        subprocess.run(['cc', '-std=c11', '-O1', '-Wall', '-Wextra', '-Werror',
                        '-fsanitize=address,undefined', '-fno-sanitize-recover=undefined',
                        '-I', port / 'zcompat/include', '-I', port / 'platform/include',
                        *flags, test, '-o', exe], check=True)
        subprocess.run([exe], check=True)
print('RX stats: quiet, verbose and TDMA diagnostics passed')
