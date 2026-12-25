/* BL702S GPIO28 is both SW0 and the ROM boot strap. Sample only on timed PDS wakes. */
#pragma once
#include <stdbool.h>
#include <stdint.h>

/* On the running tracker let a release settle for the same interval as
 * a tap. A contact break shorter than this continues the original hold. */
#define ZC_BUTTON_RELEASE_MS 50
#define ZC_BUTTON_HOLD_MS 1000u
#define ZC_BUTTON_CANCEL_MS 5000u
#define ZC_BUTTON_GROUP_MS (1000 + ZC_BUTTON_RELEASE_MS)

static inline bool zc_button_release_pending(int64_t start, int64_t duration, int64_t now)
{
    return duration > ZC_BUTTON_RELEASE_MS && now - (start + duration) < ZC_BUTTON_RELEASE_MS;
}

/* Once green, time the press up to its physical release. Settling a
 * release just before the deadline must not turn it into a cancellation. */
enum zc_hold_action { ZC_HOLD_WAIT, ZC_HOLD_RELEASE, ZC_HOLD_CANCEL };

static inline enum zc_hold_action zc_hold_sample(int64_t start, int64_t duration, int64_t now)
{
    if ((duration ? duration : now - start) >= ZC_BUTTON_CANCEL_MS) return ZC_HOLD_CANCEL;
    if (!duration || zc_button_release_pending(start, duration, now)) return ZC_HOLD_WAIT;
    return ZC_HOLD_RELEASE;
}

/* Nominal 32.768 kHz. The first high starts the same blue interval as in
 * the running app. The following samples count elapsed intervals. */
#define ZC_OFF_IDLE_TICKS 16384u
#define ZC_OFF_KEY_MS 125u
#define ZC_OFF_KEY_TICKS (32768u * ZC_OFF_KEY_MS / 1000u)
#define ZC_OFF_HOLD_SAMPLES (1u + ZC_BUTTON_HOLD_MS / ZC_OFF_KEY_MS)
#define ZC_OFF_CANCEL_SAMPLES (1u + ZC_BUTTON_CANCEL_MS / ZC_OFF_KEY_MS)
#define ZC_OFF_RELEASE_SAMPLES 2u

struct zc_off_key {
    uint8_t pressed;
    uint8_t released;
    bool armed;
};

enum zc_off_action { ZC_OFF_IDLE, ZC_OFF_CHECK, ZC_OFF_BLUE, ZC_OFF_GREEN, ZC_OFF_BOOT };

/* A held strap at entry, or one trapped down for five seconds, has to be
 * released before starting a new gesture. A brief break after qualification
 * restarts the release check. Never reset with the BOOT strap asserted. */
static inline enum zc_off_action zc_off_sample(struct zc_off_key *key, bool high)
{
    if (high) {
        key->released = 0;
        if (!key->armed) return ZC_OFF_IDLE;
        if (++key->pressed == ZC_OFF_CANCEL_SAMPLES) {
            key->armed = false;
            key->pressed = 0;
            return ZC_OFF_IDLE;
        }
        return key->pressed >= ZC_OFF_HOLD_SAMPLES ? ZC_OFF_GREEN : ZC_OFF_BLUE;
    }
    if (key->released < ZC_OFF_RELEASE_SAMPLES) ++key->released;
    if (key->pressed >= ZC_OFF_HOLD_SAMPLES)
        return key->released == ZC_OFF_RELEASE_SAMPLES ? ZC_OFF_BOOT : ZC_OFF_GREEN;
    key->pressed = 0;
    if (key->released < ZC_OFF_RELEASE_SAMPLES) return ZC_OFF_CHECK;
    key->armed = true;
    return ZC_OFF_IDLE;
}
