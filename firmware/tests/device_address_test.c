#include <assert.h>
#include <string.h>
#include "zc_nrf_compat.h"

struct zc_nrf_ficr zc_nrf_ficr;

int main(void)
{
    /* Set all 16 unused bits to catch leakage into the printed address. */
    NRF_FICR->DEVICEADDR[0] = 0x01234567u;
    NRF_FICR->DEVICEADDR[1] = 0xffffcdefu;
    const uint8_t expected[] = {0x67, 0x45, 0x23, 0x01, 0xef, 0xcd};
    assert(zc_device_address() == UINT64_C(0xcdef01234567));
    assert(!memcmp(NRF_FICR->DEVICEADDR, expected, sizeof(expected)));
    assert(((zc_device_address() << 16) | 0x0f93) == UINT64_C(0xcdef012345670f93));
    return 0;
}
