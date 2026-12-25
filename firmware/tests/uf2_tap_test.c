/* cc -std=c11 -Wall -Wextra -Werror -Ifirmware/platform/include firmware/tests/uf2_tap_test.c -o /tmp/uf2_tap_test && /tmp/uf2_tap_test
 * SW0 double tap -> boot2 UF2 drive. Taps are grouped like the fork's button_thread (a group closes 1 s after
 * its last settled release on a 20 ms poll). USB eligibility uses the physical release times. */
#include <assert.h>
#include <stdio.h>

#include "zc_uf2_entry.h"
#include "zc_button_off.h"

/* Times are release times in ms. Returns 1 for UF2, 10 + presses for a
 * group passed to the fork's click actions, or 0 if nothing happened. */
static int run(int64_t configured_ms, const int64_t *taps, int n)
{
    int presses = 0, result = 0;
    int64_t first = 0, last = 0;
    for (int64_t t = 0; t < 20000; t += 20) {
        for (int i = 0; i < n; i++) {
            int64_t settled = taps[i] + ZC_BUTTON_RELEASE_MS;
            if (settled > t - 20 && settled <= t) {
                presses++;
                last = taps[i];
                if (presses == 1) first = last;
            }
        }
        if (presses && t - last > ZC_BUTTON_GROUP_MS) {
            if (zc_uf2_tap_qualifies(t >= configured_ms ? configured_ms : -1, presses, first, last)) {
                return 1;
            }
            result = 10 + presses;
            presses = 0;
        }
    }
    return result;
}

int main(void)
{
    const int64_t cfg = 5000;
    /* plugged in (configured at 5 s), double tap shortly after: UF2 */
    assert(run(cfg, (int64_t[]){ 5400, 5700 }, 2) == 1);
    /* the second tap lands right at the 3 s limit: UF2; just after it: the fork's 2-click action */
    assert(run(cfg, (int64_t[]){ 7000, 7980 }, 2) == 1);
    assert(run(cfg, (int64_t[]){ 7400, 8000 }, 2) == 1);
    assert(run(cfg, (int64_t[]){ 4999, 5400 }, 2) == 12);
    assert(run(cfg, (int64_t[]){ 7500, 8100 }, 2) == 12);
    /* taps before the host configured USB do not count */
    assert(run(cfg, (int64_t[]){ 3000, 3300 }, 2) == 12);
    assert(run(cfg, (int64_t[]){ 4900, 5300 }, 2) == 12);
    /* on battery, never configured: calibration as before */
    assert(run(-1, (int64_t[]){ 5400, 5700 }, 2) == 12);
    /* single and triple taps inside the window keep their fork meaning (pairing reset = 3) */
    assert(run(cfg, (int64_t[]){ 5400 }, 1) == 11);
    assert(run(cfg, (int64_t[]){ 5400, 5700, 6000 }, 3) == 13);
    /* two separate single taps (1 s apart) are two groups, neither a double tap */
    assert(run(cfg, (int64_t[]){ 5200, 6400 }, 2) == 11);
    /* the pure predicate */
    assert(zc_uf2_tap_qualifies(1000, 2, 1000, 4000));
    assert(!zc_uf2_tap_qualifies(1000, 2, 999, 1500));
    assert(!zc_uf2_tap_qualifies(1000, 2, 1500, 4001));
    assert(!zc_uf2_tap_qualifies(-1, 2, 1500, 2000));
    assert(!zc_uf2_tap_qualifies(1000, 1, 1500, 1500));
    assert(!zc_uf2_tap_qualifies(1000, 2, 1500, 1500));
    assert(!zc_uf2_tap_qualifies(1000, 2, 1500, 1400));
    assert(!zc_uf2_tap_qualifies(1000, 3, 1500, 2000));
    int64_t late = (int64_t)UINT32_MAX - 100;
    assert(zc_uf2_tap_qualifies(late, 2, late + 150, late + 3000));
    assert(!zc_uf2_tap_qualifies(late, 2, late + 150, late + 3001));
    assert(ZC_BOOT2_UF2 == ('U' | 'F' << 8 | '2' << 16));
    assert(ZC_BOOT2_USB(25) == ('U' | 'S' << 8 | 'B' << 16 | 25u << 24));
    printf("uf2_tap_test: all checks passed\n");
    return 0;
}
