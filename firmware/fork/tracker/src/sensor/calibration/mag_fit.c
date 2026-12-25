/* SPDX-License-Identifier: MIT */
#include "mag_fit.h"
#include "ellipsoid.h"
#include <errno.h>
#include <string.h>

#define TARGET .5f
#define MIN_POINTS 48
#define FIT_PASSES 6
#define MAX_PIVOT_SPREAD 80

static float length(const float v[3])
{
	return sqrtf(v[0]*v[0] + v[1]*v[1] + v[2]*v[2]);
}

static float radius(const float model[4][3], const float x[3], unsigned *bin)
{
	float y[3] = {0};
	for (unsigned i = 0; i < 3; i++) {
		for (unsigned j = 0; j < 3; j++) y[i] += model[i+1][j] * (x[j] - model[0][j]);
	}
	*bin = mag_cell(y);
	return length(y) / TARGET;
}

static bool within_prior(const float m[4][3], const float old[4][3])
{
	float bias = 0, change = 0, base = 0;
	for (unsigned i = 0; i < 4; i++) {
		for (unsigned j = 0; j < 3; j++) {
			float d = m[i][j] - old[i][j];
			if (i) {
				change += d*d;
				base += old[i][j]*old[i][j];
			} else {
				bias += d*d;
			}
		}
	}
	return bias <= .125f*.125f && change <= .35f*.35f*base;
}

int magneto_robust_fit(unsigned slots, mag_fit_read_fn read, mag_fit_poll_fn poll, void *ctx,
	const float previous[4][3], float field_norm, float output[4][3], struct mag_fit_result *result)
{
	if (!read || !output || !result || slots < MIN_POINTS || slots > UINT16_MAX) return -EINVAL;
	float m[4][3] = {{0},{1,0,0},{0,1,0},{0,0,1}}, prior[4][3];
	float energy = 0;
	unsigned count = 0;
	for (unsigned i = 0; i < slots; i++) {
		if (!(i % 16) && poll && !poll(ctx)) return -ECANCELED;
		float x[3];
		if (!read(ctx, i, x)) continue;
		energy += x[0]*x[0] + x[1]*x[1] + x[2]*x[2];
		for (unsigned j = 0; j < 3; j++) m[0][j] += x[j];
		count++;
	}
	if (count < MIN_POINTS) return -EDOM;
	/* Normalize by the observed RMS distance from the centroid so a weak
	 * field alone does not look like poor directional coverage. */
	float variance = energy / count;
	for (unsigned j = 0; j < 3; j++) {
		m[0][j] /= count;
		variance -= m[0][j]*m[0][j];
	}
	if (!(variance > .01f) || !isfinite(variance)) return -EDOM;
	float scale = sqrtf(variance);
	if (previous) {
		if (!(field_norm > 1e-6f && field_norm <= 1e6f)) return -ERANGE;
		for (unsigned i = 0; i < 3; i++) {
			m[0][i] = previous[0][i];
			for (unsigned j = 0; j < 3; j++) {
				float a = previous[i+1][j] * (TARGET / field_norm);
				if (!isfinite(a) || fabsf(a - previous[j+1][i]*(TARGET/field_norm)) > 1e-4f)
					return -EDOM;
				m[i+1][j] = a;
			}
			if (!(m[i+1][i] > 0)) return -EDOM;
		}
		memcpy(prior, m, sizeof(prior));
	} else if (field_norm != 0) {
		return -EINVAL;
	}

	/* Translate and scale before taking fourth moments. Use bounded passes
	 * with decreasing influence for off-shell observations. Always score
	 * the final model on the complete frozen set, including rejected points. */
	float spread = 0;
	for (unsigned pass = 0; pass <= FIT_PASSES; pass++) {
		uint16_t cells[MAG_CELLS] = {0};
		unsigned occupied = 0, good = 0;
		float squares = 0, sum = 0;
		for (unsigned i = 0; i < slots; i++) {
			if (!(i % 16) && poll && !poll(ctx)) return -ECANCELED;
			float x[3];
			unsigned bin;
			if (!read(ctx, i, x)) continue;
			float r = radius(m, x, &bin);
			if (!isfinite(r)) return -EDOM;
			sum += r;
			float e = fabsf(r - 1);
			if (e <= .06f) {
				good++;
				if (!cells[bin]++) occupied++;
			}
			e = fminf(e, .18f);
			squares += e*e;
		}
		if (pass == FIT_PASSES) {
			float rms = sqrtf(squares / count);
			/* Clipped RMS alone can hide two different fields. Require
			 * 85% of all observations inside the 6% radial band. */
			if (good * 20 < count * 17 || occupied < 10 || rms > .08f) return -EDOM;
			if (poll && !poll(ctx)) return -ECANCELED;
			memcpy(output, m, sizeof(m));
			*result = (struct mag_fit_result){TARGET, spread, rms};
			return 0;
		}

		struct ellipsoid fit = {0};
		bool cold = !pass && !previous;
		if (!(sum > 0) || !isfinite(sum)) return -EDOM;
		/* A fixed sensor noise floor occupies a larger fraction of a weak
		 * field. Broaden the refinement weights there, keeping the same
		 * final acceptance and independent validation thresholds. */
		float width = pass < 2 ? .06f : fmaxf(.05f, .025f / scale);
		for (unsigned i = 0; i < slots; i++) {
			if (!(i % 16) && poll && !poll(ctx)) return -ECANCELED;
			float x[3];
			unsigned bin;
			if (!read(ctx, i, x)) continue;
			float r = radius(m, x, &bin);
			/* A cold start needs a broad initial band for soft iron. Robust
			 * weighting starts here, before a burst can bias the first fit. */
			float z = cold ? (r * count / sum - 1) / .22f : (r - 1) / width;
			float inv_weight = (1 + z*z) * (1 + z*z); /* Geman-McClure */
			if (!cold) {
				/* Remove (r+1)^2 from the squared algebraic residual.
				 * Eight virtual counts bound the leverage of a sparse bin. */
				if (r > 2.5f || (pass >= 2 && fabsf(r - 1) > .14f)) continue;
				inv_weight *= (1+r)*(1+r) * (8 + cells[bin]);
			}
			for (unsigned j = 0; j < 3; j++) x[j] = (x[j] - m[0][j]) / scale;
			ellipsoid_add(&fit, x, 1 / inv_weight);
		}
		float delta[4][3];
		int err = ellipsoid_solve(&fit, TARGET/scale, delta, &spread);
		if (err) return err;
		/* A shallow arc can have a tiny radial error and a badly wrong
		 * center. Reject weakly constrained fits before recentering. */
		if (spread > MAX_PIVOT_SPREAD) return -EDOM;
		for (unsigned j = 0; j < 3; j++) delta[0][j] = m[0][j] + scale*delta[0][j];
		if (length(delta[0]) > 2 || (previous && !within_prior(delta, prior))) return -ERANGE;
		memcpy(m, delta, sizeof(m));
	}
	return -EDOM;
}
