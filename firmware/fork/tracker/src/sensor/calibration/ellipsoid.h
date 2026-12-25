/* SPDX-License-Identifier: MIT */
#ifndef SLIMENRF_ELLIPSOID_H
#define SLIMENRF_ELLIPSOID_H

/* Packed lower triangle of a 9x9 normal matrix, followed by its RHS.
 * Zero before the first observation. Calibration thread only. */
struct ellipsoid {
	double normal[45];
	double rhs[9];
};

void ellipsoid_add(struct ellipsoid *fit, const float xyz[3], float weight);

/* For partial accelerometer captures with fewer than nine poses. Apply
 * only after collection, before solving. */
void ellipsoid_diagonal_only(struct ellipsoid *fit);

/* Return a bias and symmetric positive definite correction, without imposing
 * a rotation on the sensor axes. On failure leave the output untouched. */
int ellipsoid_solve(const struct ellipsoid *fit, float radius, float out[4][3], float *condition);
#endif
