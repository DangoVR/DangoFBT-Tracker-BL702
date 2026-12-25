#include <assert.h>
#include <stdio.h>
#include "zc_link.h"

static bool window(struct zc_power_window *w, uint32_t start, int rssi, int fault)
{
    for (unsigned i = 0; i < 10; ++i)
        zc_power_sample(w, start + i*100, rssi, i == 2 ? fault : 0);
    return zc_power_offer(w, start + 990);
}

int main(void)
{
    assert(ZC_LINK_DEFAULT_AUTO_POWER);
    assert(ZC_LINK_DEFAULT_RATE == 120);
    assert(zc_rate_ticks(6, ZC_LINK_DEFAULT_RATE, 0, 48) == 44);
    assert(zc_rate_ticks(6, ZC_LINK_DEFAULT_RATE, 1, 54) == 54);
    assert(zc_rate_ticks(7, ZC_LINK_DEFAULT_RATE, 0, 40) == 40);
    struct zc_power_window a = {0}, b = {0};
    assert(!window(&a, 0, 50, 0));
    assert(!window(&a, 1000, 50, 0));
    assert(window(&a, 2000, 50, 0));
    assert(!window(&b, 2000, 25, 0));
    assert(window(&a, 3000, 58, 0));
    assert(!window(&a, 4000, 59, 0));
    assert(!window(&a, 5000, 30, 0));
    assert(!window(&a, 6000, 30, 0));
    assert(!window(&a, 7000, 30, 1)); /* gap */
    assert(!window(&a, 8000, 30, 0));
    assert(!window(&a, 9000, 30, 0));
    assert(!window(&a, 12000, 30, 0)); /* stale */
    assert(!window(&a, 13000, 0, 0));
    assert(!window(&a, 14000, -1, 0));
    assert(!window(&a, 15000, 30, 3)); /* tracker restart */
    assert(!window(&a, UINT32_MAX-1700, 40, 0));
    assert(!window(&a, UINT32_MAX-700, 40, 0));
    assert(window(&a, 299, 40, 0));
    assert(!zc_power_offer(&a, 2299)); /* empty window */
    uint8_t hello[] = {ZC_SERIAL_MAGIC, 9, 0, ZC_POWER_CAP};
    assert(zc_power_capable(hello));
    hello[2] = 1;
    assert(!zc_power_capable(hello));
    hello[2] = hello[3] = 0;
    assert(!zc_power_capable(hello)); /* old tracker */
    uint8_t grant[] = {ZC_POWER_CAP, 9, 10, 0};
    assert(zc_power_granted(grant, 9) && !zc_power_granted(grant, 8));
    grant[2] = 0;
    assert(!zc_power_granted(grant, 9));
    assert(zc_rate_ticks(6, 0, 0, 48) == 48);
    assert(zc_rate_ticks(6, 150, 0, 48) == 34);
    assert(zc_rate_ticks(7, 150, 0, 40) == 40);
    assert(zc_rate_ticks(6, 150, 1, 54) == 54);
    assert(zc_rate_ticks(1, 150, 0, 64) == 64);
    puts("Link admission, power hysteresis, loss, session and ODR profiles OK");
}
