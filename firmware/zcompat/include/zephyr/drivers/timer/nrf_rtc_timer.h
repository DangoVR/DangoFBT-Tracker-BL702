/* nRF RTC channel API (relay v3 broadcast scheduling): not available on BL702, callers fall back. */
#ifndef ZCOMPAT_NRF_RTC_TIMER_H_
#define ZCOMPAT_NRF_RTC_TIMER_H_
#include <errno.h>
#include <stdint.h>
#include <zephyr/kernel.h>
typedef void (*z_nrf_rtc_timer_compare_handler_t)(int32_t id, uint64_t expire_time, void *user_data);
static inline int z_nrf_rtc_timer_chan_alloc(void) { return -ENOMEM; }
static inline void z_nrf_rtc_timer_chan_free(int32_t chan) { (void)chan; }
static inline bool z_nrf_rtc_timer_compare_int_lock(int32_t chan) { (void)chan; return false; }
static inline void z_nrf_rtc_timer_compare_int_unlock(int32_t chan, bool key) { (void)chan; (void)key; }
static inline uint32_t z_nrf_rtc_timer_compare_evt_address_get(int32_t chan) { (void)chan; return 0; }
static inline uint64_t z_nrf_rtc_timer_get_ticks(k_timeout_t t) { return (uint64_t)(-2 - t.ticks); }
static inline uint64_t z_nrf_rtc_timer_read(void) { return (uint64_t)k_uptime_ticks(); }
static inline int z_nrf_rtc_timer_exact_set(int32_t chan, uint64_t target, z_nrf_rtc_timer_compare_handler_t h, void *u)
{ (void)chan; (void)target; (void)h; (void)u; return -ENOTSUP; }
static inline int z_nrf_rtc_timer_set(int32_t chan, uint64_t target, z_nrf_rtc_timer_compare_handler_t h, void *u)
{ (void)chan; (void)target; (void)h; (void)u; return -ENOTSUP; }
static inline void z_nrf_rtc_timer_abort(int32_t chan) { (void)chan; }
#endif
