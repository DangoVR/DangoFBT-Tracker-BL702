/* SPDX-License-Identifier: MIT */
#ifndef SLIMENRF_MAG_FIT_H
#define SLIMENRF_MAG_FIT_H
#include <stdbool.h>
#include <stdint.h>
#include <math.h>

typedef bool (*mag_fit_read_fn)(void *ctx, unsigned index, float out[3]);
typedef bool (*mag_fit_poll_fn)(void *ctx);
struct mag_fit_result {
	float field_norm;
	float condition; /* spread of Cholesky pivots */
	float rms;
};

#define MAG_CELLS 24
static inline unsigned mag_cell(const float v[3])
{
	unsigned a = fabsf(v[1]) > fabsf(v[0]) ? 1 : 0;
	if (fabsf(v[2]) > fabsf(v[a])) a = 2;
	return a * 8 + (v[0] < 0) + 2 * (v[1] < 0) + 4 * (v[2] < 0);
}

/* read=false skips a slot. poll=false cancels. The input is a frozen set.
 * Output/result are untouched on failure. A previous model, when supplied,
 * is normalized from its measured field_norm to the common 0.5 G target. */
int magneto_robust_fit(unsigned slots, mag_fit_read_fn read_sample, mag_fit_poll_fn poll, void *ctx,
	const float previous[4][3], float field_norm, float output[4][3], struct mag_fit_result *result);
#endif
