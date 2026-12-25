/* printk/logging, CRC helpers, reboot, random, hwinfo for the Zephyr compat layer. */
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>

#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/logging/log_ctrl.h>
#include <zephyr/random/random.h>
#include <zephyr/sys/crc.h>
#include <zephyr/sys/reboot.h>
#include <zephyr/drivers/hwinfo.h>

#include <string.h>
#include "bflb_efuse.h"
#include "bflb_sec_trng.h"
#include "bl702_glb.h"

/* Provided by the platform console (USB CDC); must not block. */
#ifdef ZC_ROLE_TRACKER
#include "zc_serial.h"
#endif
extern void zc_console_write(const char *buf, size_t len);

int vsnprintk(char *str, size_t size, const char *fmt, va_list ap)
{
    return vsnprintf(str, size, fmt, ap);
}

int snprintk(char *str, size_t size, const char *fmt, ...)
{
    va_list ap;
    va_start(ap, fmt);
    int r = vsnprintf(str, size, fmt, ap);
    va_end(ap);
    return r;
}

/*
 * Formatting buffer: Zephyr's printk streams characters, so fork thread stacks are sized without
 * room for a line buffer. Threads share one static buffer under a mutex; ISRs (rare, short
 * messages) use a small stack buffer. Before the scheduler starts there is only one context.
 */
#define FMT_BUF_LEN 256
#define FMT_ISR_LEN 96
static char fmt_buf[FMT_BUF_LEN];
static StaticSemaphore_t fmt_mutex_obj;
static SemaphoreHandle_t fmt_mutex;

__attribute__((constructor)) static void fmt_mutex_init(void)
{
    fmt_mutex = xSemaphoreCreateMutexStatic(&fmt_mutex_obj);
}

/* small stack buffer, no mutex: ISRs and callers holding irq_lock (Zephyr allows printk there) */
static bool fmt_small(void)
{
    unsigned long m;
    __asm__ volatile("csrr %0, mstatus" : "=r"(m));
    return k_is_in_isr() || !(m & 8UL);
}

#define FMT_BEGIN(buf, cap)                                                                                       \
    bool _small = fmt_small();                                                                                 \
    char _isr_buf[_small ? FMT_ISR_LEN : 1];                                                                   \
    bool _locked = !_small && xTaskGetSchedulerState() == taskSCHEDULER_RUNNING;                               \
    if (_locked) {                                                                                             \
        xSemaphoreTake(fmt_mutex, portMAX_DELAY);                                                              \
    }                                                                                                          \
    char *buf = _small ? _isr_buf : fmt_buf;                                                                   \
    size_t cap = _small ? FMT_ISR_LEN : FMT_BUF_LEN
#define FMT_END()                                                                                                 \
    do {                                                                                                       \
        if (_locked) {                                                                                         \
            xSemaphoreGive(fmt_mutex);                                                                         \
        }                                                                                                      \
    } while (0)

void vprintk(const char *fmt, va_list ap)
{
    FMT_BEGIN(buf, cap);
    int n = vsnprintf(buf, cap, fmt, ap);
    if (n > 0) {
        if (n >= (int)cap) {
            n = (int)cap - 1;
        }
        zc_console_write(buf, (size_t)n);
    }
    FMT_END();
}

void printk(const char *fmt, ...)
{
    va_list ap;
    va_start(ap, fmt);
    vprintk(fmt, ap);
    va_end(ap);
}

static const char *const lvl_tag[] = { "", "err", "wrn", "inf", "dbg" };

static struct log_backend_control_block uart_backend_cb = { .active = true };
static const struct log_backend uart_backend = { .name = "log_backend_uart", .cb = &uart_backend_cb };

const struct log_backend *log_backend_get_by_name(const char *backend_name)
{
    (void)backend_name;
    return &uart_backend;
}

void log_backend_enable(const struct log_backend *backend, void *ctx, uint32_t level)
{
    (void)level;
    if (backend) {
        backend->cb->ctx = ctx;
        backend->cb->active = true;
    }
}

void log_backend_disable(const struct log_backend *backend)
{
    if (backend) {
        backend->cb->active = false;
    }
}

void zlog_emit(int level, const char *module, const char *fmt, ...)
{
    if (!uart_backend_cb.active
#ifdef ZC_ROLE_TRACKER
        && !zc_serial_active()
#endif
    ) {
        return;
    }
    uint32_t ms = k_uptime_get_32();
    FMT_BEGIN(buf, cap);
    int n = snprintf(buf, cap, "[%02lu:%02lu:%02lu.%03lu] <%s> %s: ", (unsigned long)(ms / 3600000),
                     (unsigned long)(ms / 60000 % 60), (unsigned long)(ms / 1000 % 60), (unsigned long)(ms % 1000),
                     lvl_tag[level & 7 ? (level > 4 ? 4 : level) : 0], module);
    va_list ap;
    va_start(ap, fmt);
    if (n < (int)cap - 2) {
        n += vsnprintf(buf + n, cap - 2 - n, fmt, ap);
    }
    va_end(ap);
    if (n > (int)cap - 3) {
        n = (int)cap - 3;
    }
    buf[n++] = '\r';
    buf[n++] = '\n';
    zc_console_write(buf, (size_t)n);
    FMT_END();
}

void zlog_hexdump(int level, const char *module, const void *data, size_t len, const char *str)
{
    const uint8_t *p = data;
    if (!uart_backend_cb.active
#ifdef ZC_ROLE_TRACKER
        && !zc_serial_active()
#endif
    ) {
        return;
    }
    zlog_emit(level, module, "%s (%u bytes)", str, (unsigned)len);
    for (size_t i = 0; i < len; i += 16) {
        char line[64];
        int n = 0;
        for (size_t j = i; j < len && j < i + 16; j++) {
            n += snprintf(line + n, sizeof(line) - n, "%02x ", p[j]);
        }
        line[n++] = '\r';
        line[n++] = '\n';
        zc_console_write(line, (size_t)n);
    }
}

void zlog_panic(void)
{
}

/* ------------------------------------------------------------------ CRC */
uint8_t crc8(const uint8_t *src, size_t len, uint8_t polynomial, uint8_t initial_value, bool reversed)
{
    uint8_t crc = initial_value;
    for (size_t i = 0; i < len; i++) {
        crc ^= src[i];
        for (int j = 0; j < 8; j++) {
            if (reversed) {
                if (crc & 0x01) {
                    crc = (crc >> 1) ^ polynomial;
                } else {
                    crc >>= 1;
                }
            } else {
                if (crc & 0x80) {
                    crc = (crc << 1) ^ polynomial;
                } else {
                    crc <<= 1;
                }
            }
        }
    }
    return crc;
}

uint8_t crc8_ccitt(uint8_t val, const void *buf, size_t cnt)
{
    /* Zephyr's table-driven crc8_ccitt: poly 0x07, MSB first */
    const uint8_t *p = buf;
    for (size_t i = 0; i < cnt; i++) {
        val ^= p[i];
        for (int j = 0; j < 8; j++) {
            val = (val & 0x80) ? (uint8_t)((val << 1) ^ 0x07) : (uint8_t)(val << 1);
        }
    }
    return val;
}

uint16_t crc16(uint16_t poly, uint16_t seed, const uint8_t *src, size_t len)
{
    uint16_t crc = seed;
    for (size_t i = 0; i < len; i++) {
        crc ^= (uint16_t)src[i] << 8;
        for (int j = 0; j < 8; j++) {
            crc = (crc & 0x8000) ? (uint16_t)((crc << 1) ^ poly) : (uint16_t)(crc << 1);
        }
    }
    return crc;
}

uint16_t crc16_itu_t(uint16_t seed, const uint8_t *src, size_t len)
{
    return crc16(0x1021, seed, src, len);
}

uint16_t crc16_ccitt(uint16_t seed, const uint8_t *src, size_t len)
{
    /* Zephyr crc16_ccitt: reflected 0x8408 */
    uint16_t crc = seed;
    for (size_t i = 0; i < len; i++) {
        crc ^= src[i];
        for (int j = 0; j < 8; j++) {
            crc = (crc & 1) ? (uint16_t)((crc >> 1) ^ 0x8408) : (uint16_t)(crc >> 1);
        }
    }
    return crc;
}

uint32_t crc32_ieee_update(uint32_t crc, const uint8_t *data, size_t len)
{
    crc = ~crc;
    for (size_t i = 0; i < len; i++) {
        crc ^= data[i];
        for (int j = 0; j < 8; j++) {
            crc = (crc & 1) ? (crc >> 1) ^ 0xEDB88320u : crc >> 1;
        }
    }
    return ~crc;
}

uint32_t crc32_ieee(const uint8_t *data, size_t len)
{
    return crc32_ieee_update(0x0, data, len);
}

uint32_t crc32_c(uint32_t crc, const uint8_t *data, size_t len, bool first_pkt, bool last_pkt)
{
    if (first_pkt) {
        crc = 0xffffffffu;
    }
    for (size_t i = 0; i < len; i++) {
        crc ^= data[i];
        for (int j = 0; j < 8; j++) {
            crc = (crc & 1) ? (crc >> 1) ^ 0x82F63B78u : crc >> 1;
        }
    }
    return last_pkt ? ~crc : crc;
}

/* ------------------------------------------------------------------ reboot / random / hwinfo */
FUNC_NORETURN void sys_reboot(int type)
{
    (void)type;
    k_busy_wait(20000);
    zc_boot_strap_wait_release();
    GLB_SW_POR_Reset();
    for (;;) {
    }
}

static uint32_t rng_state;

uint32_t sys_rand32_get(void)
{
    if (!rng_state) {
        /* Seed from the hardware generator. The chip id and the timer alone repeat from boot to boot (the
         * first caller runs at nearly the same microsecond), and the tracker's per-boot event identity is
         * drawn here: a repeat makes the receiver take a new boot for the old one. */
        uint8_t id[8], trng[32] = { 0 };
        bflb_efuse_get_chipid(id);
        (void)bflb_trng_read(NULL, trng);
        uint32_t seed;
        memcpy(&seed, trng, sizeof(seed));
        rng_state = seed ^ ((uint32_t)id[0] << 24 | id[1] << 16 | id[2] << 8 | id[3]) ^ (uint32_t)zc_time_us() ^ 0x9E3779B9u;
    }
    /* xorshift32 mixed with the free-running timer */
    uint32_t x = rng_state ^ (uint32_t)zc_time_us();
    x ^= x << 13;
    x ^= x >> 17;
    x ^= x << 5;
    rng_state = x ? x : 0x2545F491u;
    return rng_state;
}

void sys_rand_get(void *dst, size_t len)
{
    uint8_t *p = dst;
    while (len) {
        uint32_t r = sys_rand32_get();
        size_t n = len < 4 ? len : 4;
        memcpy(p, &r, n);
        p += n;
        len -= n;
    }
}

int sys_csrand_get(void *dst, size_t len)
{
    sys_rand_get(dst, len);
    return 0;
}

ssize_t hwinfo_get_device_id(uint8_t *buffer, size_t length)
{
    uint8_t id[8];
    bflb_efuse_get_chipid(id);
    /* Big-endian like the nRF FICR id as consumed by the fork (8 bytes) */
    size_t n = length < sizeof(id) ? length : sizeof(id);
    memcpy(buffer, id, n);
    return (ssize_t)n;
}

int hwinfo_get_reset_cause(uint32_t *cause)
{
    *cause = 0;
    return 0;
}

int hwinfo_clear_reset_cause(void)
{
    return 0;
}

int hwinfo_get_supported_reset_cause(uint32_t *supported)
{
    *supported = 0;
    return 0;
}
