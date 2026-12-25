#ifndef ZCOMPAT_LOGGING_LOG_H_
#define ZCOMPAT_LOGGING_LOG_H_
#include <stddef.h>
#include <stdint.h>
#include <zephyr/sys/printk.h>
#include <zephyr/toolchain.h>

#define LOG_LEVEL_NONE 0
#define LOG_LEVEL_ERR 1
#define LOG_LEVEL_WRN 2
#define LOG_LEVEL_INF 3
#define LOG_LEVEL_DBG 4

#ifndef ZCOMPAT_LOG_MAX_LEVEL
#if ZC_DIAGNOSTICS
#define ZCOMPAT_LOG_MAX_LEVEL LOG_LEVEL_INF
#else
#define ZCOMPAT_LOG_MAX_LEVEL LOG_LEVEL_WRN
#endif
#endif
#ifndef CONFIG_LOG_MAX_LEVEL
#define CONFIG_LOG_MAX_LEVEL ZCOMPAT_LOG_MAX_LEVEL
#endif

#define Z_LOG_LVL_PICK(_, lvl, ...) lvl
#define Z_LOG_LVL(...) Z_LOG_LVL_PICK(_, ##__VA_ARGS__, LOG_LEVEL_INF)

#define LOG_MODULE_REGISTER(name, ...)                                   \
    static const char __zlog_module[] __maybe_unused = #name;            \
    static const int __zlog_level __maybe_unused = Z_LOG_LVL(__VA_ARGS__)
#define LOG_MODULE_DECLARE(name, ...) LOG_MODULE_REGISTER(name, ##__VA_ARGS__)
#define LOG_LEVEL_SET(level) static const int __zlog_level_set __maybe_unused = (level)

void zlog_emit(int level, const char *module, const char *fmt, ...) __printf_like(3, 4);
void zlog_hexdump(int level, const char *module, const void *data, size_t len, const char *str);

#define Z_LOG(lvl, fmt, ...)                                                       \
    do {                                                                           \
        if ((lvl) <= __zlog_level && (lvl) <= ZCOMPAT_LOG_MAX_LEVEL) {             \
            zlog_emit((lvl), __zlog_module, fmt, ##__VA_ARGS__);                   \
        }                                                                          \
    } while (0)

#define LOG_ERR(...) Z_LOG(LOG_LEVEL_ERR, __VA_ARGS__)
#define LOG_WRN(...) Z_LOG(LOG_LEVEL_WRN, __VA_ARGS__)
#define LOG_INF(...) Z_LOG(LOG_LEVEL_INF, __VA_ARGS__)
#define LOG_DBG(...) Z_LOG(LOG_LEVEL_DBG, __VA_ARGS__)
#define LOG_PRINTK(...) printk(__VA_ARGS__)
#define LOG_RAW(...) printk(__VA_ARGS__)

#define Z_LOG_HEX(lvl, data, len, str)                                             \
    do {                                                                           \
        if ((lvl) <= __zlog_level && (lvl) <= ZCOMPAT_LOG_MAX_LEVEL) {             \
            zlog_hexdump((lvl), __zlog_module, (data), (len), (str));              \
        }                                                                          \
    } while (0)
#define LOG_HEXDUMP_ERR(d, l, s) Z_LOG_HEX(LOG_LEVEL_ERR, d, l, s)
#define LOG_HEXDUMP_WRN(d, l, s) Z_LOG_HEX(LOG_LEVEL_WRN, d, l, s)
#define LOG_HEXDUMP_INF(d, l, s) Z_LOG_HEX(LOG_LEVEL_INF, d, l, s)
#define LOG_HEXDUMP_DBG(d, l, s) Z_LOG_HEX(LOG_LEVEL_DBG, d, l, s)

void zlog_panic(void);
#define LOG_PANIC() zlog_panic()

#endif
