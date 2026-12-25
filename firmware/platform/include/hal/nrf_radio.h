/* nRF RADIO names used by esb.h / receiver esb.c on BL702 (no such peripheral: LMAC154 is used). */
#ifndef ZC_HAL_NRF_RADIO_H_
#define ZC_HAL_NRF_RADIO_H_
#include <stdint.h>
#define NRF_RADIO_MODE_NRF_1MBIT 0
#define NRF_RADIO_MODE_NRF_2MBIT 1
#define NRF_RADIO_MODE_NRF_250KBIT 2
#define NRF_RADIO_MODE_BLE_1MBIT 3
#define NRF_RADIO_MODE_BLE_2MBIT 4
#define RADIO_MODE_MODE_Nrf_250Kbit 2
#define RADIO_CRCCNF_LEN_Disabled 0
#define RADIO_CRCCNF_LEN_One 1
#define RADIO_CRCCNF_LEN_Two 2
#define RADIO_TXPOWER_TXPOWER_Pos8dBm 8
#define RADIO_TXPOWER_TXPOWER_Pos4dBm 4
#define RADIO_TXPOWER_TXPOWER_0dBm 0
#define RADIO_TXPOWER_TXPOWER_Neg4dBm (-4)
#define RADIO_TXPOWER_TXPOWER_Neg8dBm (-8)
#define RADIO_TXPOWER_TXPOWER_Neg12dBm (-12)
#define RADIO_TXPOWER_TXPOWER_Neg16dBm (-16)
#define RADIO_TXPOWER_TXPOWER_Neg20dBm (-20)
#define RADIO_TXPOWER_TXPOWER_Neg40dBm (-40)
#define RADIO_STATE_STATE_Disabled 0
struct zc_nrf_radio_regs {
    volatile uint32_t STATE;
};
extern struct zc_nrf_radio_regs zc_nrf_radio;
#define NRF_RADIO (&zc_nrf_radio)
#endif
