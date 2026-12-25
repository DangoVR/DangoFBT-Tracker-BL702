#ifndef ZCOMPAT_LOGGING_LOG_CTRL_H_
#define ZCOMPAT_LOGGING_LOG_CTRL_H_
#include <stdbool.h>
#include <stdint.h>
#include <zephyr/logging/log.h>
static inline void log_panic(void) { zlog_panic(); }
static inline bool log_process(void) { return false; }
static inline uint32_t log_buffered_cnt(void) { return 0; }

/* One backend ("log_backend_uart" = the CDC console). Disabling it mutes LOG_* output, like
 * Zephyr's UART backend; printk is unaffected. */
struct log_backend_control_block {
    void *ctx;
    bool active;
};
struct log_backend {
    const char *name;
    struct log_backend_control_block *cb;
};
const struct log_backend *log_backend_get_by_name(const char *backend_name);
void log_backend_enable(const struct log_backend *backend, void *ctx, uint32_t level);
void log_backend_disable(const struct log_backend *backend);
#endif
