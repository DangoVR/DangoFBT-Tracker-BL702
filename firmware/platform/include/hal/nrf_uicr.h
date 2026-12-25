/* nRF UICR layout subset for the fork's customer_info.c. BL702 has no UICR: CUSTOMER reads erased
 * (0xFFFFFFFF), i.e. "not provisioned", and the fork falls back to its defaults. */
#ifndef ZC_HAL_NRF_UICR_H_
#define ZC_HAL_NRF_UICR_H_
#include <stdint.h>
typedef struct {
    uint32_t RESERVED[32];
    uint32_t CUSTOMER[32];
} NRF_UICR_Type;
extern const NRF_UICR_Type zc_nrf_uicr;
#define NRF_UICR (&zc_nrf_uicr)
#endif
