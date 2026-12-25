#define ZC_PRX 1
#define CONFIG_SOC "bl702"
#ifdef ZC_BOARD_PCB2
#undef CONFIG_BOARD
#undef CONFIG_LED_TRI_COLOR
#undef CONFIG_RADIO_TX_POWER
#define CONFIG_BOARD "dangofbt_receiver_pcb2"
#define CONFIG_BOARD_TARGET "dangofbt_receiver_pcb2/bl702"
#define CONFIG_RADIO_TX_POWER 0 /* BL702 output, before the RFX2401C */
#else
#define CONFIG_BOARD_TARGET "m0sense/bl702"
#endif
#define CONFIG_NCS_APPLICATION_BOOT_BANNER_STRING "DangoFBT-Receiver BL702 (SlimeVR Compatible)"
#define CONFIG_KERNEL_INIT_PRIORITY_DEFAULT 40
#define CONFIG_KERNEL_INIT_PRIORITY_DEVICE 50
#define CONFIG_APPLICATION_INIT_PRIORITY 90
#include "zc_nrf_compat.h"
#include <zephyr/devicetree.h>

/* BL702 target: 100 TPS per tracker with up to 16 trackers. 32768/(16*100) = 20-tick (610 us) slots,
 * 320-tick frame = 102.4 opportunities/s per tracker at a full house; fewer trackers get wider slots. */
#define TDMA_CAP_LADDER {112, 100, 90, 80, 70} /* 16 trackers: 18/20/22/24/28-tick slots */
#ifdef ZC_TDMA_FULL_HOUSE_TEST
#define ZC_TDMA_MIN_LAYOUT_SLOTS 16
#endif
