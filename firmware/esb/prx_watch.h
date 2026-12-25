#pragma once
#include <stdbool.h>
#include <stdint.h>

/* One full re-arm per loss of an established link. Empty rooms must not
 * cause periodic retunes. RF idle while listening is always a fault. */
struct prx_watch {
    uint32_t last_rx_us;
    bool linked;
};

enum prx_action { PRX_WAIT, PRX_ENABLE, PRX_RESTART };

static inline enum prx_action prx_check(struct prx_watch *watch, uint32_t now,
                                        bool idle, bool receiving)
{
    uint32_t age = now - watch->last_rx_us;
    /* Allow turnaround and the LMAC's delayed return to RX after a reply. */
    if (age < 5000 || (!idle && !receiving)) return PRX_WAIT;
    if (watch->linked && age >= 4000000) {
        watch->linked = false;
        return PRX_RESTART;
    }
    return idle ? PRX_ENABLE : PRX_WAIT;
}
