#ifndef SLIMENRF_LED_INTERNAL_H
#define SLIMENRF_LED_INTERNAL_H

#include "led.h"

/* LED hardware (led_hw.c). Only the LED thread calls these. value: parts per ten thousand of full brightness. */
enum led_hw_color { LED_HW_DARK, LED_HW_GREEN, LED_HW_BLUE, LED_HW_RED, LED_HW_CYAN };
bool led_hw_present(void);
void led_hw_init(void);
void led_hw_show(enum led_hw_color color, uint16_t value_pptt);

#endif
