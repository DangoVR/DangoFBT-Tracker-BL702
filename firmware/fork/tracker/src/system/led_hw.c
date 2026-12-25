/* BL702-PORT: the status LED hardware, replacing the fork's generic layer. D1 per hardware/pcb/tracker/WIRING.md
 * section 6. The source pin, where the board has one, is driven high once at boot and never changed again: every
 * on, off and fade is on the sink side, active-low cathodes on PWM pads (GPIO n = PWM channel n % 5, 2 kHz).
 * The M0sense build has no LED. Only the LED thread calls these. */
#include "globals.h"
#include "led_internal.h"

#ifdef ZC_LED_GREEN_PIN
#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/pwm.h>

#define PERIOD 16000U /* XCLK (32 MHz) counts: 2 kHz */
#ifdef ZC_LED_RED_PIN
#define RED_SINK ZC_LED_RED_PIN
#else
#define RED_SINK ZC_LED_GREEN_PIN /* no red: alerts show green and differ by their pattern */
#endif
static const uint8_t sink_of[] = {[LED_HW_GREEN] = ZC_LED_GREEN_PIN, [LED_HW_BLUE] = ZC_LED_BLUE_PIN,
				  [LED_HW_RED] = RED_SINK};
static const uint8_t sinks[] = {ZC_LED_GREEN_PIN, ZC_LED_BLUE_PIN,
#ifdef ZC_LED_RED_PIN
				ZC_LED_RED_PIN,
#endif
};

bool led_hw_present(void)
{
	return true;
}
void led_hw_show(enum led_hw_color color, uint16_t value_pptt)
{
	uint32_t pulse = (value_pptt > 10000 ? 10000U : value_pptt) * PERIOD / 10000U;
	for (unsigned i = 0; i < ARRAY_SIZE(sinks); i++) {
		/* PWM_POLARITY_INVERTED: the pad is low (sinking, lit) for the first `pulse` counts of each period */
		bool lit = color == LED_HW_CYAN ? sinks[i] == ZC_LED_GREEN_PIN || sinks[i] == ZC_LED_BLUE_PIN
						 : color != LED_HW_DARK && sinks[i] == sink_of[color];
		(void)zc_pwm_set(sinks[i], PERIOD, lit ? pulse : 0, PWM_POLARITY_INVERTED);
	}
}
void led_hw_init(void)
{
	led_hw_show(LED_HW_DARK, 0); /* sinks off before the source comes up */
#ifdef ZC_LED_SOURCE_PIN
	(void)gpio_pin_configure(DEVICE_DT_GET(DT_NODELABEL(gpio0)), ZC_LED_SOURCE_PIN, GPIO_OUTPUT_HIGH);
#endif
}
#else
bool led_hw_present(void)
{
	return false;
}
void led_hw_show(enum led_hw_color color, uint16_t value_pptt)
{
	(void)color;
	(void)value_pptt;
}
void led_hw_init(void)
{
}
#endif
