#ifndef ZC_SLOT_H
#define ZC_SLOT_H
#include <stdint.h>
#include <stdbool.h>
/* Tracker TX slot API (connection task only). Times are low32 local microseconds. */
struct zc_tx_plan { uint32_t generation, frame, cutoff_us, target_us, latest_us; uint8_t cap; };
/* Next own TDMA slot; 0 < cap <= requested bytes fit it. Does not consume the slot. */
int zc_tx_plan(uint8_t requested, struct zc_tx_plan *p);
/* Sleep until the prep cutoff. -EAGAIN if notified (new data, cancel) first. */
int zc_slot_wait(const struct zc_tx_plan *p);
/* Kick the radio at target; 0 only if the frame really started. */
int zc_tx_submit(const struct zc_tx_plan *p, const uint8_t *body, uint8_t n);
/* Invalidate outstanding plans (session, layout or clock change) and wake the owner. */
void zc_slot_cancel(void);
/* OTA handoff: stop the radio for good (resume undoes it), report channel and address. */
int zc_radio_stop(uint32_t deadline_us, uint8_t *rf, uint8_t addr[5]);
void zc_radio_resume(void);
/* Receiver: an OTA session may start for this linked tracker. */
bool zc_ota_ready(uint8_t id);
/* Wake the connection task (task notification slot 0); safe from ISRs. */
void connection_tracker_event_wake(void);
#endif
