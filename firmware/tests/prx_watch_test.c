#include <assert.h>
#include "../esb/prx_watch.h"

int main(void)
{
    uint32_t start = UINT32_MAX - 2000;
    struct prx_watch w = {.last_rx_us = start};

    /* Fresh start, idle immediately after a reply, and missed RX_ON. */
    assert(prx_check(&w, start + 4999, true, false) == PRX_WAIT);
    assert(prx_check(&w, start + 5000, true, false) == PRX_ENABLE);
    assert(prx_check(&w, start + 5000000, false, true) == PRX_WAIT);

    w = (struct prx_watch){.last_rx_us = start, .linked = true};
    assert(prx_check(&w, start + 5000, true, false) == PRX_ENABLE);
    assert(prx_check(&w, start + 3999999, false, true) == PRX_WAIT);
    /* A busy radio defers recovery without consuming the one-shot. */
    assert(prx_check(&w, start + 4000000, false, false) == PRX_WAIT);
    assert(prx_check(&w, start + 4100000, false, true) == PRX_RESTART);
    assert(prx_check(&w, start + 9000000, false, true) == PRX_WAIT);
    assert(prx_check(&w, start + 10000000, true, false) == PRX_ENABLE);

    /* Traffic resumes, then even repeated idle retries fail to restore RX. */
    w = (struct prx_watch){.last_rx_us = start + 10000000, .linked = true};
    assert(prx_check(&w, start + 11000000, true, false) == PRX_ENABLE);
    assert(prx_check(&w, start + 14000000, true, false) == PRX_RESTART);
    assert(prx_check(&w, start + 20000000, false, true) == PRX_WAIT);
    return 0;
}
