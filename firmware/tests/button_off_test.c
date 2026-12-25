/* BL702S SW0 after shutdown. One argument to sample() is one real PDS wake. */
#include <assert.h>
#include <stdio.h>

#include "zc_button_off.h"

static struct zc_off_key armed(void)
{
    struct zc_off_key key = {0};
    assert(zc_off_sample(&key, false) == ZC_OFF_CHECK);
    assert(zc_off_sample(&key, false) == ZC_OFF_IDLE);
    return key;
}

/* Sweep every possible phase of a physical press against the idle clock.
 * While a hold is being qualified the fast sampling period applies. */
static void check_phase(unsigned first, unsigned duration, bool expect_wake)
{
    struct zc_off_key key = armed();
    unsigned blue = 0, green = 0;
    for (unsigned now = first; ; now += ZC_OFF_KEY_TICKS) {
        bool high = now < duration;
        enum zc_off_action action = zc_off_sample(&key, high);
        if (high) {
            if (now - first < 32768) {
                assert(action == ZC_OFF_BLUE);
                ++blue;
            } else {
                assert(action == ZC_OFF_GREEN);
                ++green;
            }
        } else if (now - duration < ZC_OFF_KEY_TICKS) {
            /* The first low cannot reset. Keep the release cue until
             * the next sample confirms that the strap is really low. */
            assert(action == (expect_wake ? ZC_OFF_GREEN : ZC_OFF_CHECK));
        }
        if (action == ZC_OFF_BOOT) {
            assert(expect_wake && !high && blue == 8 && green >= 1);
            assert(now - duration >= ZC_OFF_KEY_TICKS && now - duration < 2 * ZC_OFF_KEY_TICKS);
            return;
        }
        if (action == ZC_OFF_IDLE) {
            assert(!expect_wake && !high && !green);
            return;
        }
        assert(now < duration + 2 * ZC_OFF_KEY_TICKS);
    }
}

int main(void)
{
    /* The running tracker filters sub-tap gaps before handing off to PDS.
     * Use absolute times past 32-bit uptime wrap. */
    int64_t start = (int64_t)UINT32_MAX - 10;
    assert(!zc_button_release_pending(start, 50, start + 51));
    assert(zc_button_release_pending(start, 700, start + 749));
    assert(!zc_button_release_pending(start, 700, start + 750));
    assert(zc_button_release_pending(start, 1350, start + 1351));
    assert(!zc_button_release_pending(start, 1350, start + 1400));
    assert(zc_hold_sample(start, 0, start + 1000) == ZC_HOLD_WAIT);
    assert(zc_hold_sample(start, 0, start + 4999) == ZC_HOLD_WAIT);
    assert(zc_hold_sample(start, 0, start + 5000) == ZC_HOLD_CANCEL);
    assert(zc_hold_sample(start, 1000, start + 1049) == ZC_HOLD_WAIT);
    assert(zc_hold_sample(start, 1000, start + 1050) == ZC_HOLD_RELEASE);
    assert(zc_hold_sample(start, 4999, start + 5000) == ZC_HOLD_WAIT);
    assert(zc_hold_sample(start, 4999, start + 5049) == ZC_HOLD_RELEASE);
    assert(zc_hold_sample(start, 5000, start + 5050) == ZC_HOLD_CANCEL);

    for (unsigned phase = 0; phase < ZC_OFF_IDLE_TICKS; ++phase) {
        check_phase(phase, 32767, false); /* less than one second */
        check_phase(phase, 32768 + phase, false); /* released before the green sample */
        check_phase(phase, 32768 + phase + 1, true); /* release as soon as green appears */
        check_phase(phase, 49152, true); /* includes the longest idle polling delay */
        check_phase(phase, 4 * 32768, true); /* green remains visible on a longer hold */
    }

    /* A key held across entry cannot restart the board, even on release. */
    struct zc_off_key key = {0};
    for (unsigned i = 0; i < 1000; ++i) assert(zc_off_sample(&key, true) == ZC_OFF_IDLE);
    assert(zc_off_sample(&key, false) == ZC_OFF_CHECK);
    assert(zc_off_sample(&key, true) == ZC_OFF_IDLE);
    assert(zc_off_sample(&key, false) == ZC_OFF_CHECK);
    assert(zc_off_sample(&key, false) == ZC_OFF_IDLE);

    /* No retrigger, endless LED or counter wrap under a stuck button. */
    unsigned blue = 0, green = 0;
    for (unsigned i = 0; i < 1000; ++i) {
        enum zc_off_action action = zc_off_sample(&key, true);
        blue += action == ZC_OFF_BLUE;
        green += action == ZC_OFF_GREEN;
        assert(action != ZC_OFF_BOOT);
        assert((action == ZC_OFF_IDLE) == (i >= 40));
    }
    assert(blue == 8 && green == 32);
    assert(zc_off_sample(&key, false) == ZC_OFF_CHECK);
    assert(zc_off_sample(&key, false) == ZC_OFF_IDLE);

    /* A gap before qualification starts over. A gap afterwards only
     * counts as release when both successive samples are low. */
    for (unsigned i = 0; i < 8; ++i) assert(zc_off_sample(&key, true) == ZC_OFF_BLUE);
    assert(zc_off_sample(&key, false) == ZC_OFF_CHECK);
    for (unsigned i = 0; i < 8; ++i) assert(zc_off_sample(&key, true) == ZC_OFF_BLUE);
    assert(zc_off_sample(&key, true) == ZC_OFF_GREEN);
    assert(zc_off_sample(&key, false) == ZC_OFF_GREEN);
    assert(zc_off_sample(&key, true) == ZC_OFF_GREEN);
    assert(zc_off_sample(&key, false) == ZC_OFF_GREEN);
    assert(zc_off_sample(&key, false) == ZC_OFF_BOOT);
    puts("button_off_test passed");
    return 0;
}
