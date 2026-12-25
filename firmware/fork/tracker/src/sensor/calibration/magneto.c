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
#include <zephyr/sys/util.h>
#include "globals.h"
#include "util.h"

#include <float.h>
#include <math.h>
#include "mag_common.h"

bool mag_bainv_structurally_ok(const float m_inv[4][3], float bias_limit)
{
	/* Retain structural validation for every candidate, including imported
	 * matrices: v_epsilon()'s CMSIS path treats NaN as in-range. */
	if (!v_finite(&m_inv[0][0], 12)) {
		return false;
	}
	float zero[3] = {0};
	float diagonal[3];

	for (int i = 0; i < 3; i++) {
		diagonal[i] = m_inv[i + 1][i];
	}

	float magnitude = v_avg(diagonal);
	float average[3] = {magnitude, magnitude, magnitude};
	float max_gain = MAX(MAX(fabsf(diagonal[0]), fabsf(diagonal[1])), fabsf(diagonal[2]));
	float limit = bias_limit > 0.0f ? bias_limit : MAX(fabsf(magnitude) * 2.0f, 0.1f);

	if (!v_epsilon(m_inv[0], zero, limit) || !v_epsilon(diagonal, average, MAX(fabsf(magnitude) * 0.2f, 0.1f))
		|| max_gain <= 0.0f || max_gain > MAG_CAL_MAX_AXIS_GAIN) {
		return false;
	}

	/* Magneto produces a symmetric positive definite correction. Permit only
	 * float-roundoff asymmetry, then test its symmetric part using LDL^T.
	 * Normalize by the largest diagonal so the pivot floor is relative to
	 * matrix gain, not field units; zero/negative and numerically singular
	 * corrections must not become usable models after a clear or import. */
	const float tolerance = 16.0f * FLT_EPSILON;
	for (int row = 0; row < 3; row++) {
		for (int col = row + 1; col < 3; col++) {
			if (fabsf(m_inv[row + 1][col] - m_inv[col + 1][row]) > tolerance * max_gain) {
				return false;
			}
		}
	}
	float a = diagonal[0] / max_gain;
	float b = (0.5f * m_inv[1][1] + 0.5f * m_inv[2][0]) / max_gain;
	float c = (0.5f * m_inv[1][2] + 0.5f * m_inv[3][0]) / max_gain;
	float d = diagonal[1] / max_gain;
	float e = (0.5f * m_inv[2][2] + 0.5f * m_inv[3][1]) / max_gain;
	float f = diagonal[2] / max_gain;
	if (a <= tolerance) {
		return false;
	}
	float pivot2 = d - b * b / a;
	if (pivot2 <= tolerance || !isfinite(pivot2)) {
		return false;
	}
	float cross = e - b * c / a;
	float pivot3 = f - c * c / a - cross * cross / pivot2;
	return isfinite(pivot3) && pivot3 > tolerance;
}
