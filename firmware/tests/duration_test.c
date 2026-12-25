#include <assert.h>
#include <stddef.h>
#define CONFIG_SYS_CLOCK_TICKS_PER_SEC 32768
#include "zc_duration.h"

static void check(uint64_t ticks)
{
    uint64_t us = ((__uint128_t)ticks * 1000000) / CONFIG_SYS_CLOCK_TICKS_PER_SEC;
    struct zc_duration t = zc_duration_from_ticks(ticks);
    assert(t.hours == us / 3600000000u);
    assert(t.minutes == us / 60000000u % 60);
    assert(t.seconds == us / 1000000u % 60);
    assert(t.micros == us % 1000000u);
}

int main(void)
{
    const uint64_t seconds[] = {
        0, 1, 59, 60, 3599, 3600, 86399, 86400, 131071, 131072,
        365u * 86400u * 20u, UINT32_MAX, UINT64_C(1) << 32,
    };
    for (size_t i = 0; i < sizeof(seconds) / sizeof(seconds[0]); i++) {
        for (unsigned tick = 0; tick < CONFIG_SYS_CLOCK_TICKS_PER_SEC; tick++) {
            check(seconds[i] * CONFIG_SYS_CLOCK_TICKS_PER_SEC + tick);
        }
    }
    return 0;
}
