/* Exercise the actual power mailbox with single-threaded RTOS stubs. */
#include <assert.h>
#include <stdbool.h>
#include <stdio.h>

struct k_spinlock { bool locked; };
struct k_sem { unsigned signals; };
typedef unsigned k_spinlock_key_t;
static k_spinlock_key_t k_spin_lock(struct k_spinlock *lock)
{
    assert(!lock->locked);
    lock->locked = true;
    return 1;
}
static void k_spin_unlock(struct k_spinlock *lock, k_spinlock_key_t key)
{
    assert(lock->locked && key == 1);
    lock->locked = false;
}
static void k_sem_give(struct k_sem *sem) { ++sem->signals; }

#include "../fork/tracker/src/system/power_request.h"

static bool blocks_wom(struct power_request_mailbox *box)
{
    k_spinlock_key_t key = k_spin_lock(&box->lock);
    bool blocked = power_request_blocks_wom(box);
    k_spin_unlock(&box->lock, key);
    return blocked;
}

int main(void)
{
    struct power_request_mailbox box = {0};
    struct k_sem wake = {0};
    uint32_t first, retry;
    assert(!blocks_wom(&box));
    assert(power_request_submit(&box, SYS_POWER_REQ_BUTTON_OFF, &wake) == 0);
    assert(power_request_submit(&box, SYS_POWER_REQ_BUTTON_OFF, &wake) == 0);
    assert(blocks_wom(&box) && wake.signals == 1);
#ifdef ZC_BOARD_BL702S
    assert(power_request_submit(&box, SYS_POWER_REQ_SYSTEM_OFF, &wake) == -EBUSY);
#else
    assert(power_request_submit(&box, SYS_POWER_REQ_SYSTEM_OFF, &wake) == 0);
#endif
    assert(power_request_begin(&box, &first) == SYS_POWER_REQ_BUTTON_OFF);

    /* An aborted OTA leaves the original button request on retry. */
    assert(power_request_ota_reserve(&box) == 0);
    assert(!power_request_start_physical(&box, false));
    power_request_finish(&box, SYS_POWER_REQ_BUTTON_OFF, first, false);
    assert(power_request_begin(&box, &retry) == SYS_POWER_REQ_NONE);
    power_request_ota_resolve(&box, false, &wake);
    assert(blocks_wom(&box));
    assert(power_request_begin(&box, &retry) == SYS_POWER_REQ_BUTTON_OFF && retry == first);
    assert(power_request_start_physical(&box, false));
    assert(power_request_ota_reserve(&box) == -EBUSY);
    power_request_finish(&box, SYS_POWER_REQ_BUTTON_OFF, retry, true);
    assert(!blocks_wom(&box));

    /* A committed update always reboots. No stale button intent leaks
     * into a later command shutdown or private battery transition. */
    assert(power_request_submit(&box, SYS_POWER_REQ_BUTTON_OFF, &wake) == 0);
    assert(power_request_ota_reserve(&box) == 0);
    power_request_ota_resolve(&box, true, &wake);
    assert(power_request_begin(&box, &retry) == SYS_POWER_REQ_REBOOT);
    assert(power_request_start_physical(&box, true));
    power_request_finish(&box, SYS_POWER_REQ_REBOOT, retry, true);
    assert(power_request_submit(&box, SYS_POWER_REQ_SYSTEM_OFF, &wake) == 0);
    assert(power_request_start_physical(&box, false));
    power_request_finish_private(&box);
    assert(power_request_begin(&box, &retry) == SYS_POWER_REQ_SYSTEM_OFF);
    puts("power_request_test passed");
    return 0;
}
