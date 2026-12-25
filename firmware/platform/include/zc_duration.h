#ifndef ZC_DURATION_H_
#define ZC_DURATION_H_

#include <stdint.h>

_Static_assert(CONFIG_SYS_CLOCK_TICKS_PER_SEC == 32768, "BL702 duration conversion assumes 32768 Hz");

struct zc_duration {
    uint32_t hours, minutes, seconds, micros;
};

/* Split before scaling so accumulated uptime can exceed 17.8 years without
 * overflowing ticks * 1000000. Only the hours need a 64-bit division on RV32. */
static inline struct zc_duration zc_duration_from_ticks(uint64_t ticks)
{
    const uint64_t seconds = ticks / 32768u;
    const uint64_t hours = seconds / 3600u;
    const uint32_t subhour = (uint32_t)(seconds - hours * 3600u);
    const uint32_t fraction = ticks % 32768u;
    return (struct zc_duration){
        .hours = (uint32_t)hours,
        .minutes = subhour / 60u,
        .seconds = subhour % 60u,
        .micros = fraction * 15625u / 512u, /* 1000000 / 32768, rounded down */
    };
}

#endif
