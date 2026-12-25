/* SPDX-License-Identifier: MIT */
#ifndef SLIMENRF_MAG_POINT_H
#define SLIMENRF_MAG_POINT_H
#include <stdbool.h>
#include <stdint.h>

/* Training history only. Never quantize the live fusion or validation input.
 * Q13 in gauss retains all but one bit of the MMC5603's 16384 counts/G.
 * Reject out-of-range readings rather than folding or clipping them. */
struct mag_point {
	int16_t raw[3];
	uint16_t lifetime;
};

static inline bool mag_encode(struct mag_point *p, const float raw[3])
{
	for (unsigned i = 0; i < 3; i++) {
		float x = raw[i] * 8192;
		if (!(x >= -32767 && x <= 32767)) return false;
		p->raw[i] = (int16_t)(x + (x < 0 ? -.5f : .5f));
	}
	return p->raw[0] || p->raw[1] || p->raw[2];
}

static inline void mag_decode(const struct mag_point *p, float raw[3])
{
	for (unsigned i = 0; i < 3; i++) raw[i] = p->raw[i] * (1.0f / 8192);
}

/* Milliseconds remaining at the 32-bit summary epoch. Saturating subtraction
 * prevents expired points reappearing after a long gap or a 16-bit wrap. */
static inline bool mag_age(struct mag_point *p, uint32_t elapsed)
{
	p->lifetime = elapsed < p->lifetime ? p->lifetime - elapsed : 0;
	return p->lifetime != 0;
}
#endif
