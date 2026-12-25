#define CONFIG_SOC "bl702"
#ifdef ZC_BOARD_BL702S
#undef CONFIG_SENSOR_DRV_QMI8658
#undef CONFIG_BOARD
#define CONFIG_BOARD "bl702s"
#define CONFIG_BOARD_TARGET "bl702s"
/* Match the nRF SPI profile. LSM6DSV rounds 400/100 to 480/120 Hz
 * before INTERNAL_FREQ_FINE correction. No gyro merging. */
#undef CONFIG_SENSOR_GYRO_ODR
#define CONFIG_SENSOR_GYRO_ODR 400
#undef CONFIG_SENSOR_UPDATE_TIME_LOW_NOISE_MS
#define CONFIG_SENSOR_UPDATE_TIME_LOW_NOISE_MS 6
#else
#define CONFIG_BOARD_TARGET "m0sense/bl702"
#endif
#define CONFIG_NCS_APPLICATION_BOOT_BANNER_STRING "DangoFBT-Tracker BL702 (SlimeVR Compatible)"
#define CONFIG_KERNEL_INIT_PRIORITY_DEFAULT 40
#define CONFIG_KERNEL_INIT_PRIORITY_DEVICE 50
#define CONFIG_APPLICATION_INIT_PRIORITY 90
#define CONFIG_CLOCK_CONTROL_NRF 1 /* compat onoff manager: BL702 HF clock is always on */
#include "zc_nrf_compat.h"
#include <zephyr/devicetree.h>

/* BL702-PORT: PING + ACK transaction length in 32768 Hz ticks (admission <= 8 ticks, PING TX done
 * ~0.6-0.77 ms, ACK received <= 1.07 ms later): sizes the TDMA ping guard (connection/tdma.c). */
#define TDMA_PING_TXN_TICKS 72

/* Keep the deployed margin for calibration, including the interrupt frame.
 * Recheck high-water marks on hardware before reducing this allocation. */
#define CALIBRATION_THREAD_STACK_SIZE 6144

#define ZC_WD_TRACKER 1
#include "zc_watchdog.h"

#if !ZC_DIAGNOSTICS
/* No UICR manufacturing record on BL702. */
#undef CONFIG_CUSTOMER_INFO
#define CONFIG_CUSTOMER_INFO 0
#endif
