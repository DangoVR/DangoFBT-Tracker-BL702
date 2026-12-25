/* SPDX-License-Identifier: MIT */
#include "ellipsoid.h"
#include <errno.h>
#include <stdbool.h>
#include <float.h>
#include <math.h>
#include <string.h>

/* x'Qx + 2u'x + c = 0. Fix trace(Q) = 3 instead of fixing c, which can
 * vanish when the hard-iron offset places the origin on the ellipsoid.
 * Q = I + [[a,d,e],[d,b,f],[e,f,-a-b]]. Accumulate only independent terms. */
void ellipsoid_add(struct ellipsoid *fit, const float xyz[3], float weight)
{
	double x = xyz[0], y = xyz[1], z = xyz[2];
	double row[] = {x*x-z*z, y*y-z*z, 2*x*y, 2*x*z, 2*y*z, 2*x, 2*y, 2*z, 1};
	double target = -(x*x + y*y + z*z);
	unsigned pos = 0;
	for (unsigned i = 0; i < 9; i++) {
		double w = row[i] * weight;
		for (unsigned j = 0; j <= i; j++) {
			fit->normal[pos++] += w * row[j];
		}
		fit->rhs[i] += w * target;
	}
}

static unsigned idx(unsigned i, unsigned j)
{
	return i * (i + 1) / 2 + j;
}

void ellipsoid_diagonal_only(struct ellipsoid *fit)
{
	/* Six independent poses can identify bias and diagonal scale, but not
	 * soft-iron cross terms. Constrain those coefficients to zero instead
	 * of inferring them from accelerometer noise within a single pose. */
	for (unsigned k = 2; k <= 4; k++) {
		for (unsigned j = 0; j < 9; j++) {
			fit->normal[k >= j ? idx(k,j) : idx(j,k)] = 0;
		}
		fit->normal[idx(k,k)] = fit->normal[idx(8,8)];
		fit->rhs[k] = 0;
	}
}

/* Undamped Cholesky. Keep double precision through the solve. In particular,
 * a small variance along one axis must not be hidden by regularization. */
static bool solve(const struct ellipsoid *fit, double x[9], float *condition)
{
	double l[45], low = DBL_MAX, high = 0;
	for (unsigned i = 0; i < 9; i++) {
		double v = fit->rhs[i];
		for (unsigned j = 0; j <= i; j++) {
			double s = fit->normal[idx(i,j)];
			for (unsigned k = 0; k < j; k++) {
				s -= l[idx(i,k)] * l[idx(j,k)];
			}
			if (j == i) {
				if (!(s > 0) || !isfinite(s)) return false;
				if (s < low) low = s;
				if (s > high) high = s;
				l[idx(i,i)] = sqrt(s);
			} else {
				l[idx(i,j)] = s / l[idx(j,j)];
				v -= l[idx(i,j)] * x[j];
			}
		}
		x[i] = v / l[idx(i,i)];
	}
	/* Pivot spread is a rank diagnostic, not a spectral condition number. */
	if (low < high * 1e-7) return false;
	if (condition) *condition = (float)(high / low);
	for (int i = 8; i >= 0; i--) {
		double v = x[i];
		for (unsigned j = i + 1; j < 9; j++) v -= l[idx(j,i)] * x[j];
		x[i] = v / l[idx(i,i)];
	}
	return true;
}

/* Cyclic Jacobi rotations on just the symmetric 3x3 shape. Columns of v
 * are orthonormal even for equal eigenvalues (including a perfect sphere). */
static bool diagonalize(float a[3][3], float v[3][3])
{
	for (unsigned sweep = 0; sweep < 6; sweep++) {
		bool done = true;
		for (unsigned i = 0; i < 3; i++) {
			unsigned j = (i + 1) % 3, k = (i + 2) % 3;
			float off = a[i][j];
			if (fabsf(off) <= 1e-7f) continue;
			done = false;
			float d = (a[j][j] - a[i][i]) * .5f;
			float t = off / (d + copysignf(sqrtf(d*d + off*off), d));
			float c = 1 / sqrtf(1 + t*t), s = t*c;
			a[i][i] -= t * off;
			a[j][j] += t * off;
			a[i][j] = a[j][i] = 0;
			float x = a[k][i], y = a[k][j];
			a[k][i] = a[i][k] = c*x - s*y;
			a[k][j] = a[j][k] = s*x + c*y;
			for (unsigned r = 0; r < 3; r++) {
				x = v[r][i];
				y = v[r][j];
				v[r][i] = c*x - s*y;
				v[r][j] = s*x + c*y;
			}
		}
		if (done) return true;
	}
	return false;
}

int ellipsoid_solve(const struct ellipsoid *fit, float radius, float out[4][3], float *condition)
{
	if (!fit || !out || !isfinite(radius) || radius <= 0) return -EINVAL;
	double x[9];
	float spread;
	if (!solve(fit, x, &spread)) return -EDOM;
	for (unsigned i = 0; i < 9; i++) {
		if (!isfinite(x[i]) || fabs(x[i]) > FLT_MAX) return -ERANGE;
	}
	float q[3][3] = {{1+x[0], x[2], x[3]}, {x[2], 1+x[1], x[4]}, {x[3], x[4], 1-x[0]-x[1]}};
	float v[3][3] = {{1,0,0}, {0,1,0}, {0,0,1}};
	if (!diagonalize(q, v)) return -EDOM;
	float model[4][3] = {0};
	float r2 = -x[8], lo = 3, hi = 0;
	for (unsigned k = 0; k < 3; k++) {
		float lambda = q[k][k];
		if (!(lambda > 0) || !isfinite(lambda)) return -EDOM;
		lo = fminf(lo, lambda);
		hi = fmaxf(hi, lambda);
		float u = 0;
		for (unsigned i = 0; i < 3; i++) u += v[i][k] * (float)x[5+i];
		/* Bias = -Q^-1 u. The squared radius is u'Q^-1 u - c. */
		r2 += u*u / lambda;
		for (unsigned i = 0; i < 3; i++) model[0][i] -= v[i][k] * (u / lambda);
	}
	if (lo * 64 < hi || !(r2 > 0) || !isfinite(r2)) return -EDOM;
	/* Principal square root V sqrt(D) V'. Mirror the triangle exactly. */
	float scale = radius / sqrtf(r2);
	if (!(scale * sqrtf(lo) >= .25f && scale * sqrtf(hi) <= 4)) return -ERANGE;
	for (unsigned i = 0; i < 3; i++) {
		if (!isfinite(model[0][i])) return -EDOM;
		for (unsigned j = 0; j <= i; j++) {
			float a = 0;
			for (unsigned k = 0; k < 3; k++) a += v[i][k] * v[j][k] * sqrtf(q[k][k]);
			model[i+1][j] = model[j+1][i] = a * scale;
		}
	}
	memcpy(out, model, sizeof(model));
	if (condition) *condition = spread;
	return 0;
}
