/* nRF HF clock control: the BL702 radio and timers always run from the 32 MHz XTAL/PLL. */
#ifndef ZCOMPAT_NRF_CLOCK_CONTROL_H_
#define ZCOMPAT_NRF_CLOCK_CONTROL_H_
#include <errno.h>
#include <stddef.h>
#include <stdint.h>
#include <zephyr/device.h>
struct onoff_manager;
struct onoff_client;
typedef void (*onoff_client_callback)(struct onoff_manager *mgr, struct onoff_client *cli, uint32_t state, int res);
struct sys_notify {
    int result;
    uint32_t flags;
    onoff_client_callback cb;
};
struct onoff_client {
    struct sys_notify notify;
};
struct onoff_manager {
    int refs;
};
#define ONOFF_STATE_ON 2U
enum clock_control_nrf_type { CLOCK_CONTROL_NRF_TYPE_HFCLK, CLOCK_CONTROL_NRF_TYPE_LFCLK };
#define CLOCK_CONTROL_NRF_SUBSYS_HF ((void *)CLOCK_CONTROL_NRF_TYPE_HFCLK)
#define CLOCK_CONTROL_NRF_SUBSYS_LF ((void *)CLOCK_CONTROL_NRF_TYPE_LFCLK)
#define CLOCK_CONTROL_NRF_ONOFF_HF CLOCK_CONTROL_NRF_SUBSYS_HF
extern struct onoff_manager zc_hf_onoff;
static inline struct onoff_manager *z_nrf_clock_control_get_onoff(void *sys) { (void)sys; return &zc_hf_onoff; }
static inline void sys_notify_init_spinwait(struct sys_notify *n) { n->result = 0; n->flags = 0; n->cb = NULL; }
static inline void sys_notify_init_callback(struct sys_notify *n, onoff_client_callback cb)
{
    n->result = 0;
    n->flags = 0;
    n->cb = cb;
}
static inline int sys_notify_fetch_result(const struct sys_notify *n, int *result) { *result = n->result; return 0; }
/* The BL702 HF clock is always on: a request completes immediately, notifying like Zephyr's onoff
 * does for an already-on service (the callback may run before onoff_request returns). */
static inline int onoff_request(struct onoff_manager *mgr, struct onoff_client *cli)
{
    int state = mgr->refs++ ? 1 : 0;
    cli->notify.result = 0;
    if (cli->notify.cb) {
        cli->notify.cb(mgr, cli, ONOFF_STATE_ON, 0);
    }
    return state;
}
static inline int onoff_release(struct onoff_manager *mgr) { if (mgr->refs) mgr->refs--; return 0; }
static inline int onoff_cancel(struct onoff_manager *mgr, struct onoff_client *cli) { (void)mgr; (void)cli; return 0; }
static inline int onoff_cancel_or_release(struct onoff_manager *mgr, struct onoff_client *cli) { (void)cli; return onoff_release(mgr); }
static inline void z_nrf_clock_bt_ctlr_hf_request(void) {}
static inline void z_nrf_clock_bt_ctlr_hf_release(void) {}
#endif
