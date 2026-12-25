/* nRF POWER HAL subset on the RAM-backed NRF_POWER block (zc_nrf_compat.h). */
#ifndef ZC_HAL_NRF_POWER_H_
#define ZC_HAL_NRF_POWER_H_
#include <stdbool.h>
#include <stdint.h>
static inline bool nrf_power_usbregstatus_vbusdet_get(const void *p_reg)
{
    (void)p_reg;
    return (NRF_POWER->USBREGSTATUS & POWER_USBREGSTATUS_VBUSDETECT_Msk) != 0;
}
#endif
