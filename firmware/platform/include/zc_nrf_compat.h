/* Force-included: nRF register blocks the fork reads directly, backed by RAM on BL702. */
#ifndef ZC_NRF_COMPAT_H_
#define ZC_NRF_COMPAT_H_
#include <stdint.h>
/* zc_main.c: before a software reset, wait for the BL702S SW0/BOOT strap to be released (no-op elsewhere). */
void zc_boot_strap_wait_release(void);
struct zc_nrf_ficr {
    uint32_t DEVICEID[2];
    uint32_t DEVICEADDR[2];
    uint32_t DEVICEADDRTYPE;
};
struct zc_nrf_power {
    volatile uint32_t GPREGRET;
    volatile uint32_t GPREGRET2;
    volatile uint32_t RESETREAS;
    volatile uint32_t USBREGSTATUS; /* VBUSDETECT always set: M0sense runs from USB */
};
/* nRF52 POWER.RESETREAS bits (BL702 reset causes are mapped onto these at boot) */
#define POWER_RESETREAS_RESETPIN_Msk (1UL << 0)
#define POWER_RESETREAS_DOG_Msk (1UL << 1)
#define POWER_RESETREAS_SREQ_Msk (1UL << 2)
#define POWER_RESETREAS_LOCKUP_Msk (1UL << 3)
#define POWER_RESETREAS_OFF_Msk (1UL << 16)
#define POWER_RESETREAS_VBUS_Msk (1UL << 20)
#define POWER_USBREGSTATUS_VBUSDETECT_Msk (1UL << 0)
/* zc_usb.c: true while a USB host has sent a start-of-frame within the last second. */
_Bool zc_usb_host_present(void);
/* zc_main.c, BL702S low-battery off: the power thread's "switch off now?" and sys_poweroff()'s hibernate. */
_Bool zc_lowbatt_off_select(_Bool empty);
void zc_lowbatt_poweroff(void);
void zc_button_poweroff(void) __attribute__((noreturn));
extern struct zc_nrf_ficr zc_nrf_ficr;     /* filled from the BL702 chip id at boot */
extern struct zc_nrf_power zc_nrf_power;
#define NRF_FICR (&zc_nrf_ficr)
#define NRF_POWER (&zc_nrf_power)

/* The low 48 bits identify this board. DEVICEADDR only has word alignment. */
static inline uint64_t zc_device_address(void)
{
    return (uint64_t)NRF_FICR->DEVICEADDR[0] |
           ((uint64_t)(NRF_FICR->DEVICEADDR[1] & 0xffffu) << 32);
}
int64_t k_uptime_ticks(void);
struct zc_nrf_rtc {
    uint32_t COUNTER;
};
extern struct zc_nrf_rtc zc_nrf_rtc1;
static inline struct zc_nrf_rtc *zc_nrf_rtc1_get(void)
{
    zc_nrf_rtc1.COUNTER = (uint32_t)k_uptime_ticks() & 0x00ffffffu; /* 24-bit RTC at 32768 Hz */
    return &zc_nrf_rtc1;
}
#define NRF_RTC1 (zc_nrf_rtc1_get())
/* nrfx helpers that nRF builds get transitively through the SoC headers */
#ifndef NRFX_ABS
#define NRFX_ABS(a) ((a) < 0 ? -(a) : (a))
#endif
#ifndef NRF_STATIC_ASSERT
#define NRF_STATIC_ASSERT(cond, msg) _Static_assert(cond, msg)
#endif
#ifndef __DMB
#define __DMB() __asm__ volatile("fence" ::: "memory")
#define __DSB() __asm__ volatile("fence" ::: "memory")
#define __ISB() __asm__ volatile("fence.i" ::: "memory")
#endif
#endif
