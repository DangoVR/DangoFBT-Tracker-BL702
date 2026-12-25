/*
	SlimeVR Code is placed under the MIT license
	Copyright (c) 2025 SlimeVR Contributors

	Permission is hereby granted, free of charge, to any person obtaining a copy
	of this software and associated documentation files (the "Software"), to deal
	in the Software without restriction, including without limitation the rights
	to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
	copies of the Software, and to permit persons to whom the Software is
	furnished to do so, subject to the following conditions:

	The above copyright notice and this permission notice shall be included in
	all copies or substantial portions of the Software.

	THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
	IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
	FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
	AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
	LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
	OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN
	THE SOFTWARE.
*/
#include "globals.h"

#include <zephyr/kernel.h>
#include <zephyr/sys/atomic.h>

#include "status.h"
#include "led.h"

static atomic_t status_state;
#define STATUS_ERRORS (SYS_STATUS_SENSOR_ERROR | SYS_STATUS_CONNECTION_ERROR | SYS_STATUS_SYSTEM_ERROR)

LOG_MODULE_REGISTER(status, LOG_LEVEL_INF);

void set_status(enum sys_status status, bool set) {
	atomic_val_t old = set ? atomic_or(&status_state, status) : atomic_and(&status_state, ~status);
	atomic_val_t changed = set ? (~old & status) : (old & status);
	if (changed & STATUS_ERRORS) {
		led_status_changed();
	}
	if (set) {
		switch (status) {
			case SYS_STATUS_SENSOR_ERROR:
				LOG_ERR("Sensor communication error");
				break;
			case SYS_STATUS_CONNECTION_ERROR:
				LOG_WRN("Connection error");
				break;
			case SYS_STATUS_SYSTEM_ERROR:
				LOG_ERR("General error");
				break;
			case SYS_STATUS_USB_CONNECTED:
				LOG_INF("USB connected");
				break;
			case SYS_STATUS_PLUGGED:
				LOG_INF("Charger plugged");
				break;
			case SYS_STATUS_BUTTON_PRESSED:
				LOG_INF("Button pressed");
				break;
			case SYS_STATUS_PAIRING_MODE:
				LOG_INF("Pairing mode active");
				break;
			case SYS_STATUS_SERIAL_ACTIVE:
				LOG_INF("Serial connected");
				break;
			default:
				break;
		}
	} else {
		LOG_INF("Cleared status: %d", status);
	}
	LOG_INF("Status: %d", (int)atomic_get(&status_state));
}

bool get_status(enum sys_status status)
{
	return atomic_get(&status_state) & status;
}

/* Pick the next active error in display order from one atomic snapshot.
 * Passing OFF starts at the first error. */
enum sys_led_pattern status_next_error(enum sys_led_pattern previous)
{
	static const struct {
		enum sys_status bit;
		enum sys_led_pattern pattern;
	} errors[] = {
		{SYS_STATUS_SENSOR_ERROR, SYS_LED_PATTERN_ERROR_A},
		{SYS_STATUS_CONNECTION_ERROR, SYS_LED_PATTERN_ERROR_B},
		{SYS_STATUS_SYSTEM_ERROR, SYS_LED_PATTERN_ERROR_C},
	};
	int active = atomic_get(&status_state);
	enum sys_led_pattern first = SYS_LED_PATTERN_OFF;
	bool after = previous == SYS_LED_PATTERN_OFF;
	for (size_t i = 0; i < ARRAY_SIZE(errors); ++i) {
		if (active & errors[i].bit) {
			if (after) {
				return errors[i].pattern;
			}
			if (first == SYS_LED_PATTERN_OFF) {
				first = errors[i].pattern;
			}
		}
		after |= previous == errors[i].pattern;
	}
	return first;
}
