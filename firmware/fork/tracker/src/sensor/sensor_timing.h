#ifndef SLIMENRF_SENSOR_TIMING_H
#define SLIMENRF_SENSOR_TIMING_H

#include "../util.h"
#include <math.h>

static inline uint32_t sensor_motion_freshness_ms(float period_s, int update_ms)
{
	/* Two fusion periods or two loop intervals, plus missed-IRQ polling slack. */
	if (!v_finite(&period_s, 1) || period_s <= 0.0f) return 0;
	return (uint32_t)ceilf(2000.0f * fmaxf(period_s, update_ms / 1000.0f)) + 10;
}

/* Both BL702 boards use a separate register transaction for temperature.
 * Never throttle the heated calibration safety path or age a failed read as fresh. */
static inline bool sensor_poll_temperature(int64_t now, float (*read_temp)(void), int64_t *last, float *temp)
{
	if (*last >= 0 && now - *last < 40) return false;
	float sample = read_temp();
	if (!v_finite(&sample, 1) || sample == 999.0f) return false; /* QMI8658 I/O error */
	*last = now;
	*temp = sample;
	return true;
}

#endif
