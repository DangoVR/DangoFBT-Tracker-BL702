/* From repo root, with TC=$BL_SDK_BASE/components/wireless/bluetooth/blestack/src/common/tinycrypt:
 * cc -Ifirmware/platform/include -I"$TC/include" firmware/tests/ota_begin_test.c "$TC"/source/{sha256,utils}.c -o /tmp/ota_begin_test
 * Also build with -DOTA_RAM=0 to exercise disabled replies. */
#include <assert.h>
#include <errno.h>
#include <stdint.h>
#include <setjmp.h>
#include <string.h>
#ifndef OTA_RAM
#define OTA_RAM 1
#endif
#define OTA_BEGIN_TEST 1
#define CONFIG_BOARD_TARGET "bl702s"
#define FW_VERSION_MAJOR 1
#define FW_VERSION_MINOR 2
#define FW_VERSION_PATCH 3
#define BUILD_YEAR 2026
#define BUILD_MONTH 12
#define BUILD_DAY 1
#define BUILD_HOUR 13
#define BUILD_MIN 45
#define BUILD_SEC 31
#include "../fork/tracker/src/system/esb_ota_flash.h"
static uint8_t connection_get_id(void) { return 3; }
uint32_t ota_image_size(void) { return 344384; }

#if OTA_RAM
typedef int atomic_t;
#define atomic_get(a) (*(a))
#define atomic_set(a,b) (*(a) = (b))
#define atomic_clear(a) atomic_set(a,0)
#define ZW_CONN 3

enum failure { OK, NO_HEADER, BAD_HASH, BAD_MAP, SMALL_FLASH, BAD_CFG, WD_WAIT, PREP_SLOW, IMU, IMU_TIMEOUT, BUS,
               IMU_SLOW, RADIO, RADIO_TIMEOUT, RADIO_SLOW, BAD_RF, LATE_BUS, WD, NO_WATCHDOG };
static enum failure fail;
static bool imu_stopped, radio_stopped;
static unsigned prepares;
static uint32_t now;
static jmp_buf entered;
static uint8_t local[64+3], live_cfg[84];
typedef struct { uint8_t bytes[84]; } spi_flash_cfg_type;
/* Deliberately map physical 0x11000, not zero, to the simulated XIP base. */
#define FLASH_XIP_BASE ((uintptr_t)local - (0x68000u - 0x11000u))
static uint32_t bflb_flash_get_image_offset(void)
{
    ++prepares;
    if (fail == PREP_SLOW) now += 20000000;
    return fail == BAD_MAP ? 0x68001 : 0x11000;
}
static uint32_t bflb_flash_get_size(void) { return fail == SMALL_FLASH ? 0x77fff : 0x80000; }
static void bflb_flash_get_cfg(uint8_t **p, uint32_t *size)
{
    *p = live_cfg; *size = fail == BAD_CFG ? 83 : sizeof(live_cfg);
}
#include "../fork/tracker/src/system/esb_ota_flash.c"
static void put32(uint8_t *p, uint32_t v) { for (int i=0; i<4; ++i) p[i] = v >> (i*8); }
static void good_region(void)
{
    /* SHA-256 of the three binary bytes "abc". */
    static const uint8_t digest[32] = {0xba,0x78,0x16,0xbf,0x8f,0x01,0xcf,0xea,
        0x41,0x41,0x40,0xde,0x5d,0xae,0x22,0x23,0xb0,0x03,0x61,0xa3,0x96,0x17,
        0x7a,0x9c,0xb4,0x10,0xff,0x61,0xf2,0x00,0x15,0xad};
    live_cfg[83] = 77;
    memset(local, 0, sizeof(local));
    memcpy(local, "OTAW", 4); local[4] = ZC_RAM_FORMAT; local[8] = 3;
    put32(local+12, ZC_RAM_LOAD); put32(local+16, ZC_RAM_EXEC);
    memcpy(local+20, digest, 32); memcpy(local+64, "abc", 3);
}
uint32_t ota_now(void) { return now; }
bool ota_bus_idle(void) { return fail != BUS && !(fail == LATE_BUS && radio_stopped); }
static int zc_wd_wait(int ch, uint32_t ms)
{
    assert(ch == ZW_CONN && ms > 0 && ms <= 20000 && !imu_stopped && !radio_stopped);
    return fail == WD_WAIT ? -EBUSY : fail == NO_WATCHDOG ? -ENODEV : 0;
}
static int main_imu_ota_suspend(void)
{
    assert(!imu_stopped && !radio_stopped);
    if (fail == IMU || fail == IMU_TIMEOUT) return fail == IMU ? -EBUSY : -ETIMEDOUT;
    if (fail == IMU_SLOW) now += 20000000;
    imu_stopped = true;
    return 0;
}
static void main_imu_resume(void) { assert(imu_stopped && !radio_stopped); imu_stopped = false; }
static int zc_radio_stop(uint32_t deadline, uint8_t *rf, uint8_t addr[5])
{
    assert(imu_stopped && !radio_stopped && (int32_t)(deadline-now) > 0);
    if (fail == RADIO || fail == RADIO_TIMEOUT) return fail == RADIO ? -EBUSY : -ETIMEDOUT;
    radio_stopped = true; *rf = fail == BAD_RF ? 16 : 8;
    memcpy(addr,"12345",5);
    if (fail == RADIO_SLOW) now = deadline;
    return 0;
}
static void zc_radio_resume(void) { assert(imu_stopped && radio_stopped); radio_stopped = false; }
static int zc_wd_takeover(void)
{
    assert(imu_stopped && radio_stopped); live_cfg[83] = 0;
    return fail == WD ? -EBUSY : fail == NO_WATCHDOG ? -ENODEV : 0;
}
void zc_enter_ram(const struct zc_ram_args *a, const uint8_t *src, uint32_t n, uint32_t entry, uint32_t size)
{
    assert((fail == OK || fail == NO_WATCHDOG) && imu_stopped && radio_stopped);
    assert(src == local+64 && n == 3 && entry == ZC_RAM_EXEC && size == sizeof(*a));
    assert(a->image_len == 4097 && a->id == 3 && a->rf == 8 && !memcmp(a->addr,"12345",5));
    assert(a->crc32 == 0x2a && a->cfg_len == 84 && a->cfg[83] == 77);
    longjmp(entered, 1);
}
#endif
#include "../fork/tracker/src/system/esb_ota.c"
static uint8_t begin[ZC_BEGIN_LEN] = {ZC_BEGIN,3,ZC_WIRE_VERSION,1,0,0,0,1,16,0,0,42,0,0,0,'b','l','7','0','2','s'};
static void expect(int reason)
{
    uint8_t out[16];
    assert(zc_ota_frame(out) == 11 && out[0] == ZC_STATUS && out[1] == 3 && out[2] == ZC_WIRE_VERSION);
    assert(!memcmp(out+3, begin+3, 4) && out[7] == upstream_status[reason] && zc_ota_status_known(out[7]));
    assert(!out[8] && !out[9] && out[10] == reason);
    assert(zc_ota_frame(out) == 11); /* still queued until submitted */
    zc_ota_frame_sent(11); assert(!zc_ota_frame(out));
}
static void rx(void) { esb_ota_process_rx_packet(begin, sizeof(begin)); }
/* FW_INFO chunks reassembled exactly as esb_ota.py parse_fw_info does. */
static void query(void)
{
    uint8_t q[3] = {ZC_QUERY, 3, ZC_WIRE_VERSION}, out[16], info[66] = {0};
    esb_ota_process_rx_packet(q, 3);
    for (unsigned i = 0; i < 6; ++i) {
        assert(zc_ota_frame(out) == 16 && out[0] == ZC_INFO && out[1] == 3 && out[2] == i);
        for (unsigned k = 0; k < 13 && 2 + i*13 + k < 66; ++k) info[2 + i*13 + k] = out[3 + k];
        zc_ota_frame_sent(16);
    }
    assert(!zc_ota_frame(out));
    uint32_t dt = (uint32_t)info[5] << 24 | info[6] << 16 | info[7] << 8 | info[8];
    assert(info[2] == 1 && info[3] == 2 && info[4] == 3);
    assert((dt >> 25) + 2020 == 2026 && (dt >> 21 & 15) == 12 && (dt >> 16 & 31) == 1 &&
           (dt >> 11 & 31) == 13 && (dt >> 5 & 63) == 45 && (dt & 31) * 2 == 30);
    assert(ota_le32(info + 9) == 344384 && info[13] == 0 && info[14] == 1);
    assert(!strcmp((char *)info + 15, "bl702s") && (info[63] << 8 | info[64]) << 12 == 0x10000);
    /* SlimeNRF-Helper (esb_ota/protocol.rs InfoChunks): bytes 0, 1 = 0x22, id; crc8 over 0..64 in 65 */
    uint8_t crc = 0;
    info[0] = 0x22;
    info[1] = 3;
    for (unsigned i = 0; i < 65; ++i) {
        crc ^= info[i];
        for (unsigned b = 0; b < 8; ++b) crc = crc & 0x80 ? (uint8_t)(crc << 1 ^ 7) : (uint8_t)(crc << 1);
    }
    assert(crc == info[65]);
}
int main(void)
{
    uint8_t ignored[16];
    query();
    begin[1] = 255; rx(); begin[1] = 2; rx(); begin[1] = 3;
    begin[3] = 0; rx(); begin[3] = 1; assert(!zc_ota_frame(ignored));
    begin[2]--; rx(); begin[2]++; assert(!zc_ota_frame(ignored));
    esb_ota_process_rx_packet(begin, 7); expect(OTA_FORMAT);
    begin[7] = 0; rx(); expect(OTA_FORMAT); begin[7] = 1;
    begin[10] = 255; rx(); expect(OTA_FORMAT); begin[10] = 0;
    begin[19] = 't'; rx(); expect(OTA_BOARD); begin[19] = '2';
#if !OTA_RAM
    rx(); expect(OTA_DISABLED); esb_ota_service(); assert(!esb_ota_is_active());
    rx(); expect(OTA_DISABLED);
#else
    struct ota_worker w;
    unsigned offsets[] = {0,4,8,8,8,12,16,16,16,16,20,52};
    uint32_t bad[] = {0,1,1,65536-63,UINT32_MAX,0,ZC_RAM_EXEC-2,ZC_RAM_EXEC+1,ZC_RAM_EXEC+2,UINT32_MAX,0,1};
    for (unsigned i=0; i<sizeof(bad)/sizeof(*bad); ++i) {
        good_region(); put32(local+offsets[i], bad[i]); assert(check_region(local, &w, 100) == OTA_BAD_REGION);
    }
    /* Entire physical region, including the last aligned entry halfword. */
    static uint8_t full[65536];
    static const uint8_t zeros_hash[32] = {
        0x5b,0xc2,0x43,0x45,0xef,0x03,0x0a,0x2f,
        0x52,0xb9,0x34,0xe1,0x2f,0xcf,0x59,0xc6,
        0x15,0xb8,0x82,0x53,0xd0,0x67,0x13,0xfb,
        0xa6,0xfe,0xb1,0xb4,0xf9,0x4f,0x7a,0xe3,
    };
    good_region(); memcpy(full,local,64); put32(full+8,sizeof(full)-64);
    put32(full+16,ZC_RAM_EXEC + sizeof(full)-66); memcpy(full+20,zeros_hash,32);
    assert(check_region(full, &w, 100) == OTA_OK && w.src == full+64 && w.len == sizeof(full)-64);
    full[65535] = 1; assert(check_region(full, &w, 100) == OTA_BAD_REGION);
    assert(check_region(NULL, &w, 100) == OTA_BAD_REGION);
    good_region(); assert(check_region(local, &w, 0) == OTA_TIMEOUT);
    rx(); expect(OTA_OK); rx(); expect(OTA_OK); assert(!prepares);
    ++begin[3]; rx(); expect(OTA_BUSY);
    uint8_t abort_op[8]; memcpy(abort_op, begin, 7); abort_op[0] = ZC_ABORT; abort_op[7] = 0;
    esb_ota_process_rx_packet(abort_op, 8); assert(esb_ota_is_active());
    --begin[3]; --abort_op[3]; esb_ota_process_rx_packet(abort_op, 8); expect(OTA_CANCELLED);
    assert(!esb_ota_is_active());
    const int reasons[] = {[NO_HEADER]=OTA_BAD_REGION,[BAD_HASH]=OTA_BAD_REGION,[BAD_MAP]=OTA_BAD_REGION,
        [SMALL_FLASH]=OTA_BAD_REGION,[BAD_CFG]=OTA_FLASH,[WD_WAIT]=OTA_BUSY,
        [PREP_SLOW]=OTA_TIMEOUT,[IMU]=OTA_BUSY,[IMU_TIMEOUT]=OTA_TIMEOUT,[BUS]=OTA_BUSY,
        [IMU_SLOW]=OTA_TIMEOUT,[RADIO]=OTA_BUSY,[RADIO_TIMEOUT]=OTA_TIMEOUT,[RADIO_SLOW]=OTA_TIMEOUT,
        [BAD_RF]=OTA_BUSY,[LATE_BUS]=OTA_BUSY,[WD]=OTA_BUSY};
    for (fail=NO_HEADER; fail<=WD; ++fail) {
        good_region(); if (fail == BAD_HASH) local[64]++;
        if (fail == NO_HEADER) memset(local, 255, sizeof(local));
        uint8_t before[sizeof(local)]; memcpy(before,local,sizeof(before));
        now = UINT32_MAX-100; /* cross timer wrap in the same stop operation */
        ++begin[3]; rx(); expect(OTA_OK); esb_ota_service(); expect(reasons[fail]);
        assert(!imu_stopped && !radio_stopped && !esb_ota_is_active());
        unsigned count = prepares; rx(); expect(reasons[fail]); esb_ota_service();
        assert(prepares == count && !memcmp(before,local,sizeof(before)));
    }
    ++begin[3]; rx(); now += 1000001; esb_ota_service(); expect(OTA_TIMEOUT);
    assert(!esb_ota_is_active() && !imu_stopped && !radio_stopped);
    good_region(); ++begin[3]; fail = NO_WATCHDOG; rx(); esb_ota_service(); assert(esb_ota_is_active()); expect(OTA_OK);
    if (!setjmp(entered)) { esb_ota_service(); assert(0); } /* boot guard / ZC_WATCHDOG=0 builds hand off too */
    imu_stopped = radio_stopped = false; abort_op[3] = begin[3]; esb_ota_process_rx_packet(abort_op, 8);
    expect(OTA_CANCELLED); assert(!esb_ota_is_active());
    good_region(); ++begin[3]; fail = OK; rx(); esb_ota_service(); assert(esb_ota_is_active()); expect(OTA_OK); if (!setjmp(entered)) { esb_ota_service(); assert(0); }
#endif
    return 0;
}
