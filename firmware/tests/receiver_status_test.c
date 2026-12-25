/* Exercise the receiver's fault selection and notification policy. */
#include <assert.h>
#include <stdbool.h>
#include <stddef.h>
#define ARRAY_SIZE(a) (sizeof(a)/sizeof(a[0]))
#define LOG_MODULE_REGISTER(...)
#define LOG_INF(...)
#define LOG_WRN(...)
#define LOG_ERR(...)
typedef long atomic_t;
typedef long atomic_val_t;
static long atomic_get(const atomic_t *p) { return *p; }
static long atomic_or(atomic_t *p, long v) { long old = *p; *p |= v; return old; }
static long atomic_and(atomic_t *p, long v) { long old = *p; *p &= v; return old; }

#include "../fork/receiver/src/system/status.c"

static unsigned notifications;
void led_status_changed(void) { notifications++; }

int main(void)
{
	const enum sys_led_pattern patterns[] = {
		SYS_LED_PATTERN_ERROR_A, SYS_LED_PATTERN_ERROR_B, SYS_LED_PATTERN_ERROR_C
	};
	set_status(SYS_STATUS_USB_CONNECTED, true);
	assert(!notifications);
	for (unsigned mask = 0; mask < 8; ++mask) {
		unsigned before = notifications;
		set_status(mask, true);
		set_status(mask, true);
		assert(notifications == before + (mask != 0));
		enum sys_led_pattern current = SYS_LED_PATTERN_OFF;
		for (int cycle = 0; cycle < 3; cycle++) {
			for (unsigned i = 0; i < 3; ++i) {
				if (mask & (1u << i)) {
					current = status_next_error(current);
					assert(current == patterns[i]);
				}
			}
		}
		set_status(mask, false);
		assert(notifications == before + 2*(mask != 0));
		assert(status_next_error(current) == SYS_LED_PATTERN_OFF);
		assert(get_status(SYS_STATUS_USB_CONNECTED));
	}
	return 0;
}
