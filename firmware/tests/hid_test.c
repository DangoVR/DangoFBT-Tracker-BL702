/* Exercise the actual receiver HID ring, RSSI update and maintenance worker. */
#include <assert.h>
#include <stdarg.h>
#include <stdio.h>
#include <string.h>
#include "../cfg/autoconf_receiver.h"
#define ZC_ROLE_RECEIVER 1
#define ZC_DIAGNOSTICS 1
#define ZCOMPAT_KERNEL_H_ /* Replace FreeRTOS and RISC-V primitives below. */
#define __noinit
#include <zephyr/sys/util.h>

static uint32_t clock_ms;
static unsigned locked, scheduled;
static unsigned irq_lock(void) { return locked++; }
static void irq_unlock(unsigned key) { assert(locked == key + 1); locked = key; }
#define k_uptime_get_32() clock_ms
#define k_uptime_get() ((int64_t)clock_ms)
typedef int32_t atomic_t, atomic_val_t;
#define ATOMIC_INIT(v) (v)
#define ATOMIC_DEFINE(name, bits) atomic_t name[1]
#define atomic_get(p) (*(p))
#define atomic_add(p, n) (*(p) += (n))
#define atomic_cas(p, a, b) (*(p) == (a) && (*(p) = (b), true))
static atomic_t atomic_set(atomic_t *p, atomic_t n) { atomic_t old = *p; *p = n; return old; }
#define atomic_test_and_set_bit(p, b) atomic_set(p, 1)
#define atomic_test_and_clear_bit(p, b) atomic_set(p, 0)
#define atomic_clear_bit(p, b) atomic_set(p, 0)
struct k_work;
struct k_timer;
struct k_work_delayable { int unused; };
#define K_TIMER_DEFINE(name, ...) int name
#define K_WORK_DEFINE(name, ...) int name
#define STRUCT_SECTION_ITERABLE(type, name) int name
#define Z_MSGQ_INITIALIZER(...) 0
#define k_msgq_get(...) (-1)
#define k_msgq_put(...) (-1)
#define k_work_schedule(...) (++scheduled)
#define k_work_reschedule(...) ((void)0)
#define k_work_submit(...) ((void)0)
#define k_work_init_delayable(...) ((void)0)
#define k_timer_start(...) ((void)0)
#define SYS_INIT(...)
#include "../fork/receiver/src/hid.c"

static const uint8_t info[16] = {0, 1, [15] = 0xcc};
static const uint8_t pose[16] = {1, 1, 8, [15] = 0xab};
static const uint8_t mag[16] = {4, 1, 9, [15] = 0xcd};
static const uint8_t ack[16] = {RCV_HID_TYPE_CMD_ACK, 1, [15] = 0xef};
static char logs[4][64];
static unsigned logged;
bool esb_get_stats_detailed_enabled(void) { return true; }
void esb_ota_relay_tick(void) {}
void zlog_emit(int level, const char *module, const char *fmt, ...)
{
    assert(level == LOG_LEVEL_INF && !strcmp(module, "hid_event"));
    assert(!locked && logged < ARRAY_SIZE(logs));
    va_list args;
    va_start(args, fmt);
    vsnprintf(logs[logged], sizeof(logs[0]), fmt, args);
    va_end(args);
    /* A producer preempts the logger while the ring is still full. */
    if (++logged == 1) hid_write_packet_n(info, 120);
}

static void expect_record(const uint8_t data[16], uint8_t last, uint32_t generation)
{
    struct tracker_report out;
    uint32_t tag;
    assert(hid_fifo_peek_batch(&out, &tag, 1) == 1 && tag == generation);
    assert(!memcmp(out.data, data, 15) && out.data[15] == last);
    hid_fifo_consume(1);
}

int main(void)
{
    hid_fifo_init();
    clock_ms = UINT32_MAX - 49;
    hid_write_packet_n((uint8_t[16]){1, 1}, 120); /* Filtered, not dropped. */
    assert(hid_fifo_is_empty());
    hid_write_packet_n(pose, 40);
    clock_ms += 99;
    hid_write_packet_n(mag, 120); /* Too early, even across uptime wrap. */
    clock_ms++;
    hid_write_packet_n(mag, 90);
    hid_write_packet_n(info, 90); /* Slot records always sample. */
    expect_record(pose, 0xab, 0);
    expect_record(mag, 0xcd, 0);
    expect_record(mag, 0xcd, 0);
    expect_record(info, 57, 0); /* Q8 EMA of 40, 90, 90 */

    hid_reset_rssi_smooth(1);
    const uint8_t ota[16] = {0xf4, 1, [15] = 0xde};
    hid_write_packet_n(ota, 0);
    hid_write_packet_n(info, 50);
    expect_record(ota, 0xde, 0);
    expect_record(info, 50, 0);
    unsigned capacity = MAX_REPORTS - HID_FIFO_PRIORITY_RESERVE;
    for (unsigned i = 0; i < capacity; i++) hid_write_packet_n((uint8_t[16]){2, 2}, 80);
    unsigned before = scheduled;
    clock_ms = 1000;
    hid_write_packet_n(info, 120);
    hid_write_packet_n(pose, 120);
    assert(scheduled == before);
    assert(hid_write_tracker_event(ack, 7));
    hid_write_packet_n(ack, 0);
    assert(!hid_write_tracker_event(ack, 7)); /* Sequence isn't a tracker ID. */
    assert(hid_get_total_drop_count() == 3 && hid_get_total_tracker_drop_count(1) == 2);
    /* A disconnected host can accumulate more than a 16-bit peak. */
    for (unsigned i = 0; i < 65536; i++) hid_write_packet_n(ack, 0);
    hid_maintenance();
    assert(logged == 2 && !strcmp(logs[0], "Dropped reports: 65539 (max: 65539)"));
    assert(!strcmp(logs[1], "HID drops trk 1: 2"));
    hid_fifo_consume(capacity);
    expect_record(ack, 0xef, 7);
    expect_record(ack, 0xef, 0);
    hid_write_packet_n(pose, 100); /* Refused samples must not move EMA or timestamp. */
    hid_write_packet_n(info, 100);
    expect_record(pose, 0xab, 0);
    expect_record(info, 67, 0); /* Q8 EMA of 50, 100, 100 */
    clock_ms += 1000;
    hid_maintenance();
    assert(logged == 4 && !strcmp(logs[2], "Dropped reports: 1 (max: 1)"));
    assert(!strcmp(logs[3], "HID drops trk 1: 1"));
    assert(hid_get_total_drop_count() == 65540 && hid_get_total_tracker_drop_count(1) == 3);
    uint8_t status[16] = {3, 1};
    uint32_t received = 500, lost = 7;
    hid_reset_rssi_smooth(1);
    hid_write_packet_n(info, 50);
    for (unsigned i = 0; i < capacity - 2; ++i) hid_write_packet_n(pose, 50);
    hid_write_status(status, 100, &received, &lost);
    assert(received == 245 && lost == 0);
    hid_write_status(status, 120, &received, &lost);
    assert(received == 245 && lost == 0);
    hid_fifo_consume(capacity - 1);
    expect_record((uint8_t[16]){3, 1, 0, 0, 255, 7}, 59, 0);
    received += 600;
    hid_write_status(status, 100, &received, &lost);
    assert(received == 80 && lost == 0);
    for (int i = 0; i < 3; ++i) expect_record((uint8_t[16]){3, 1, 0, 0, 255}, 67, 0);
    hid_write_status(status, 100, &received, &lost);
    assert(!received && !lost);
    expect_record((uint8_t[16]){3, 1, 0, 0, 80}, 74, 0);
    assert(!locked && hid_fifo_is_empty());
    return 0;
}
