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
#ifndef SLIMENRF_CAL_MAG_COMMON_H
#define SLIMENRF_CAL_MAG_COMMON_H

#include <stdbool.h>
#include <stdint.h>

/* Shared magnetometer calibration constants (manual + online paths). */
#define MAG_CAL_SLOTS 256
#define MAG_CAL_ONLINE_MIN 192
#define MAG_CAL_TRIAL_INTERVAL (MAG_CAL_SLOTS / 4)
#define MAG_CAL_MAX_AXIS_GAIN 8.0f

/* magBAinv: calibration.c; magneto_progress: cal_mag.c */
extern float magBAinv[4][3];
extern uint8_t magneto_progress;

/*
 * Structural magBAinv gate shared by stored/manual/online calibration paths.
 * Requires finite coefficients and a symmetric positive definite correction,
 * in addition to the bias, diagonal-spread and maximum-axis-gain bounds.
 * Symmetry and normalized LDL^T pivots use a 16*FLT_EPSILON roundoff margin;
 * zero, negative and numerically singular corrections are not calibrations.
 * Zero bias is valid; identity/default model provenance is the caller's policy.
 * bias_limit <= 0 → derive from diagonal magnitude * 2 (stored-cal path).
 */
bool mag_bainv_structurally_ok(const float m_inv[4][3], float bias_limit);

#endif /* SLIMENRF_CAL_MAG_COMMON_H */
