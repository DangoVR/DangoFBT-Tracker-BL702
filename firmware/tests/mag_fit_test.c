/* SPDX-License-Identifier: MIT
 * Host tests for the same packed observations and solvers as the BL702S.
 * All directions and transformations are generated here. No device required. */
#include "ellipsoid.h"
#include "mag_common.h"
#include "mag_fit.h"
#include "mag_point.h"
#include <assert.h>
#include <errno.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

enum { N = MAG_CAL_SLOTS };
static struct mag_point history[N];
static unsigned polls, cancel_at;
static const float identity[4][3] = {{0}, {1,0,0}, {0,1,0}, {0,0,1}};

#ifdef MAG_COMPARE
/* The pre-change solver used uncompressed float history. Link it only in
 * the comparison runner and keep the old and new workspaces independent. */
extern int original_fit(unsigned, mag_fit_read_fn, mag_fit_poll_fn, void *,
	const float [4][3], float, float [4][3], struct mag_fit_result *);
static float original_history[N][3];
static bool read_original(void *ctx, unsigned i, float out[3])
{
	(void)ctx;
	memcpy(out, original_history[i], sizeof(original_history[i]));
	return true;
}
#endif

/* A symmetric stretch with genuine cross-axis terms. Using a triangular
 * correction instead of a principal square root would pass a radius-only test. */
static const float shape[3][3] = {{1.09f,.07f,-.04f}, {.07f,.92f,.05f}, {-.04f,.05f,1.01f}};
static const float bias[3] = {.09f, -.055f, .037f};
static const float large[3] = {.8f, -.5f, .6f};

static void field(float x[3], float dir[3], float z, float phi, const float b[3], float radius)
{
	float r = sqrtf(1-z*z);
	dir[0] = r * cosf(phi);
	dir[1] = r * sinf(phi);
	dir[2] = z;
	for (unsigned i = 0; i < 3; i++) {
		x[i] = b[i];
		for (unsigned j = 0; j < 3; j++) x[i] += radius * shape[i][j] * dir[j];
	}
}

static bool read_point(void *ctx, unsigned i, float out[3])
{
	(void)ctx;
	if (!history[i].lifetime) return false;
	mag_decode(&history[i], out);
	return true;
}

static bool poll(void *ctx)
{
	(void)ctx;
	return ++polls != cancel_at;
}

static void trajectory(unsigned seed, const float b[3], unsigned corrupt, float noise)
{
	for (unsigned i = 0; i < N; i++) {
		float x[3], dir[3], u = (i+.5f)/N;
		/* Uneven orientation density and off-axis additive disturbance. */
		if (seed & 1) u = sqrtf(u);
		field(x, dir, 2*u-1, i*2.39996323f + seed*.731f, b, .5f);
		for (unsigned j = 0; j < 3; j++) {
			x[j] += noise * sinf(i*72.37f + seed*38.19f + j*1.2f);
		}
		if ((i*73 + seed*13) % N < corrupt) {
			x[0] += .32f;
			x[1] -= .22f;
			x[2] += .19f;
		}
#ifdef MAG_COMPARE
		memcpy(original_history[i], x, sizeof(x));
#endif
		assert(mag_encode(&history[i], x));
		history[i].lifetime = 1;
	}
}

/* Independent noiseless rotation. Check the full vector, not just the norm. */
static double error(const float m[4][3], const float b[3], float radius, float target, double *radial)
{
	double angle2 = 0, r2 = 0;
	for (unsigned i = 0; i < 511; i++) {
		float x[3], d[3];
		field(x, d, 1-2*(i+.37f)/511, i*2.39996323f+.418f, b, radius);
		double y[3] = {0}, dot = 0, cross2 = 0;
		for (unsigned j = 0; j < 3; j++) {
			for (unsigned k = 0; k < 3; k++) y[j] += m[j+1][k] * (x[k]-m[0][k]);
			dot += y[j]*d[j];
		}
		for (unsigned j = 0; j < 3; j++) {
			unsigned k = (j+1)%3;
			double c = y[j]*d[k] - y[k]*d[j];
			cross2 += c*c;
		}
		double angle = atan2(sqrt(cross2), dot);
		angle2 += angle*angle;
		double e = sqrt(dot*dot + cross2)/target-1;
		r2 += e*e;
	}
	*radial = sqrt(r2/511);
	return sqrt(angle2/511)*57.295779513;
}

static void replay(const float b[3], unsigned corrupt, float noise)
{
	double sum = 0, worst = 0, radial = 0;
	unsigned ok = 0;
#ifdef MAG_COMPARE
	double baseline = 0, old_worst = 0;
	unsigned old_ok = 0;
#endif
	for (unsigned seed = 0; seed < 32; seed++) {
		trajectory(seed, b, corrupt, noise);
		float m[4][3];
		struct mag_fit_result result;
#ifdef MAG_COMPARE
		if (!original_fit(N, read_original, poll, NULL, NULL, 0, m, &result)) {
			double r;
			double old = error(m, b, .5f, result.field_norm, &r);
			baseline += old;
			old_worst = fmax(old_worst, old);
			old_ok++;
		}
#endif
		if (magneto_robust_fit(N, read_point, poll, NULL, NULL, 0, m, &result)) continue;
		assert(result.field_norm == .5f && result.condition > 0 && result.condition <= 1000);
		double rms;
		double a = error(m, b, .5f, result.field_norm, &rms);
		assert(isfinite(a) && isfinite(rms));
		sum += a;
		worst = fmax(worst, a);
		radial = fmax(radial, rms);
		ok++;
	}
	assert(ok == 32);
	printf("bias %.2f, spikes %u, noise %.4f | %u/32 accepted, angular RMS mean %.5f deg, worst %.5f deg, max radial RMS %.6f\n",
		b[0], corrupt, noise, ok, sum / ok, worst, radial);
#ifdef MAG_COMPARE
	printf("  previous solver | %u/32 accepted, angular RMS mean %.5f deg, worst %.5f deg\n",
		old_ok, old_ok ? baseline / old_ok : NAN, old_worst);
	if (corrupt && old_ok == ok) assert(sum < baseline && worst < old_worst);
#endif
	assert(worst < (corrupt ? .10 : noise ? .08 : .01));
	assert(radial < .002);
}

static void reject(const float prior[4][3], int expected)
{
	float output[4][3], saved[4][3];
	memset(output, 0x5a, sizeof(output));
	memcpy(saved, output, sizeof(output));
	struct mag_fit_result r = {13,14,15}, before = r;
	polls = 0;
	int err = magneto_robust_fit(N, read_point, poll, NULL, prior, prior ? .5f : 0, output, &r);
	assert(err < 0 && (!expected || err == expected));
	assert(!memcmp(saved, output, sizeof(output)) && !memcmp(&before, &r, sizeof(r)));
}

static void contracts(void)
{
	assert(sizeof(history) == 2048);
	struct mag_point p = {.lifetime = 60001};
	assert(!mag_encode(&p, (float[3]){NAN,0,0}));
	assert(!mag_encode(&p, (float[3]){0,4,0}));
	assert(!mag_encode(&p, (float[3]){0,0,-INFINITY}));
	assert(mag_age(&p, 60000) && !mag_age(&p, 1));
	assert(!mag_age(&p, 65536));
	p.lifetime = 61000;
	assert(!mag_age(&p, UINT32_MAX));
	trajectory(3, bias, 0, 0);
	float m[4][3], prior[4][3];
	memcpy(prior, identity, sizeof(prior));
	for (unsigned i = 0; i < 3; i++) prior[i+1][i] *= 4;
	struct mag_fit_result r;
	assert(!magneto_robust_fit(N, read_point, NULL, NULL, prior, 2, m, &r));
	double rms;
	assert(error(m, bias, .5f, .5f, &rms) < .01);
	for (unsigned i = 0; i < 3; i++)
		for (unsigned j = 0; j < 3; j++) assert(m[i+1][j] == m[j+1][i]);
	cancel_at = 40;
	reject(NULL, -ECANCELED);
	cancel_at = 0;
	trajectory(0, large, 0, 0);
	reject(identity, 0);
	for (unsigned i = 0; i < N; i++) history[i].raw[2] = 0;
	reject(NULL, 0);
	trajectory(0, bias, 0, 0);
	for (unsigned i = 0; i < N; i++) history[i].raw[2] /= 80;
	reject(identity, 0);
	for (unsigned i = 0; i < N; i++) history[i].lifetime = i < 47;
	reject(NULL, 0);
}

static void acceleration(void)
{
	/* 18 poses, 500 accepted accelerometer samples per pose. */
	struct ellipsoid fit = {0};
	double sum = 0;
	for (unsigned i = 0; i < 18; i++) {
		float x[3], d[3];
		field(x, d, 1-2*(i+.5f)/18, i*2.39996323f, bias, 1);
		for (unsigned j = 0; j < 500; j++) ellipsoid_add(&fit, x, 1);
		sum += sqrt(x[0]*x[0]+x[1]*x[1]+x[2]*x[2]);
	}
	float out[4][3], saved[4][3];
	struct ellipsoid original = fit;
	assert(!ellipsoid_solve(&fit, sum/18, out, NULL));
	assert(!memcmp(&original, &fit, sizeof(fit)));
	double radial;
	assert(error(out, bias, 1, sum/18, &radial) < .001 && radial < .00001);
	memcpy(saved, out, sizeof(out));
	fit.normal[1] = NAN;
	assert(ellipsoid_solve(&fit, 1, out, NULL) < 0);
	assert(!memcmp(saved, out, sizeof(out)));

	/* A six-face timeout is still usable for axis-aligned calibration. */
	memset(&fit, 0, sizeof(fit));
	for (unsigned i = 0; i < 6; i++) {
		float x[3];
		memcpy(x, bias, sizeof(x));
		x[i/2] += (i%2 ? 1 : -1) * shape[i/2][i/2];
		for (unsigned j = 0; j < 500; j++) ellipsoid_add(&fit, x, 1);
	}
	ellipsoid_diagonal_only(&fit);
	assert(!ellipsoid_solve(&fit, 1, out, NULL));
	for (unsigned i = 0; i < 3; i++) {
		assert(fabsf(out[0][i]-bias[i]) < 1e-5f);
		for (unsigned j = 0; j < 3; j++)
			assert(fabsf(out[i+1][j]*shape[i][i] - (i == j)) < 1e-5f);
	}
}

/* Time-ordered trajectories. PRNG and sample cadence are reproducible on
 * the host. The levels are stress inputs, not measured MMC5603 statistics. */
static uint32_t rng;
static float uniform(void)
{
	rng = rng*1664525u + 1013904223u;
	return ((rng >> 8) + 1) * (1.f / 16777217.);
}
static float normal(void)
{
	float u = uniform();
	return sqrtf(-2*logf(u)) * cosf(6.2831853f*uniform());
}

enum scene { RANDOM_NOISE, BURST, OFFSET_STEP, SHALLOW, STATIONARY, HIGH_NOISE, DISTURBED, WEAK_FIELD };
static float strength(enum scene mode)
{
	return mode == WEAK_FIELD ? .24f : .5f;
}

/* Always generate the full history. Place the disturbance within the
 * requested window so we can also test continuation of the same capture. */
static void simulate(enum scene mode, unsigned seed, unsigned window)
{
	rng = seed*13969u + 427u;
	float t = 6*uniform(), drift[3] = {0};
	unsigned start = 8 + (unsigned)((window-46)*uniform());
	for (unsigned i = 0; i < N; i++) {
		float x[3], d[3];
		/* Change speed continuously and dwell on some directions. */
		t += (.065f + .06f*uniform())*(1 + .5f*sinf(.75f*t));
		float z = .94f*sinf(1.73f*t+.1f*seed), phi = t + .3f*sinf(3*t);
		if (mode == SHALLOW) z = .62f+.22f*sinf(t*1.9f);
		if (mode == STATIONARY) z = phi = .5f;
		field(x, d, z, phi, bias, strength(mode));
		for (unsigned j = 0; j < 3; j++) {
			drift[j] = .94f*drift[j] + .001f*normal();
			float sigma = mode == HIGH_NOISE ? .012f : mode == DISTURBED ? .055f : .006f;
			x[j] += sigma*normal() + drift[j];
			if (mode == BURST && i >= start && i < start+20)
				x[j] += (float[]){.29f,-.22f,.21f}[j];
			if (mode == OFFSET_STEP && i >= window/2)
				x[j] += (float[]){.19f,-.14f,.09f}[j];
			x[j] = roundf(x[j]*16384) / 16384;
		}
#ifdef MAG_COMPARE
		memcpy(original_history[i], x, sizeof(x));
#endif
		assert(mag_encode(&history[i], x));
		history[i].lifetime = 1;
	}
}

static void stress(enum scene mode, unsigned count)
{
	unsigned ok = 0;
	double sum = 0, max = 0;
#ifdef MAG_COMPARE
	unsigned old_ok = 0;
	double old_sum = 0, old_max = 0;
#endif
	for (unsigned i = 0; i < 64; i++) {
		simulate(mode, i, count);
		float m[4][3];
		struct mag_fit_result result = {0};
		double radial;
#ifdef MAG_COMPARE
		if (!original_fit(count, read_original, NULL, NULL, NULL, 0, m, &result)) {
			double a = error(m, bias, strength(mode), .5f, &radial);
			old_ok++;
			old_sum += a;
			old_max = fmax(old_max, a);
		}
#endif
		memcpy(m, identity, sizeof(m));
		struct mag_fit_result before = result;
		if (!magneto_robust_fit(count, read_point, NULL, NULL, NULL, 0, m, &result)) {
			double a = error(m, bias, strength(mode), .5f, &radial);
			assert(isfinite(a));
			ok++;
			sum += a;
			max = fmax(max, a);
		} else {
			assert(!memcmp(m, identity, sizeof(m)) && !memcmp(&before, &result, sizeof(result)));
		}
	}
	static const char *names[] = {"noise", "burst", "field step", "shallow arc", "stationary",
		"high noise", "disturbed", "weak field"};
	printf("%u samples, %-12s %u/64 accepted", count, names[mode], ok);
	if (ok) printf(" mean %.4f worst %.4f", sum/ok, max);
#ifdef MAG_COMPARE
	printf(" | old %u/64 accepted", old_ok);
	if (old_ok) printf(" mean %.4f worst %.4f", old_sum/old_ok, old_max);
#endif
	puts("");
	if (mode == OFFSET_STEP || mode == SHALLOW || mode == STATIONARY || mode == DISTURBED) {
		assert(ok == 0);
	} else {
		assert(ok == 64 && max < 1.5);
	}
}

static void burst_continuation(void)
{
	/* One sustained disturbance can bias an otherwise well-conditioned
	 * early proposal. Manual calibration must wait for the full history. */
	const unsigned windows[] = {MAG_CAL_ONLINE_MIN, N};
	for (unsigned i = 0; i < 2; i++) {
		unsigned n = windows[i];
		unsigned accepted = 0, poor = 0;
		double worst = 0;
		for (unsigned seed = 4000; seed < 5024; ++seed) {
			simulate(BURST, seed, MAG_CAL_ONLINE_MIN);
			float m[4][3];
			struct mag_fit_result fit;
			if (magneto_robust_fit(n, read_point, NULL, NULL, NULL, 0, m, &fit)) continue;
			double radial;
			double a = error(m, bias, .5f, .5f, &radial);
			assert(isfinite(a));
			accepted++;
			poor += a > 2;
			worst = fmax(worst, a);
		}
		printf("Extended burst replay, %u samples, %u/1024 accepted, %u over 2 degrees, worst %.4f\n",
			n, accepted, poor, worst);
		if (n == N) assert(accepted == 1024 && worst < 1.5);
	}
}

int main(void)
{
	/* Online calibration can propose a model earlier than manual because
	 * it must subsequently pass validation and probation on new samples. */
	for (int i = RANDOM_NOISE; i <= WEAK_FIELD; i++) stress(i, MAG_CAL_ONLINE_MIN);
	for (int i = RANDOM_NOISE; i <= WEAK_FIELD; i++) stress(i, N);
	burst_continuation();
	contracts();
	acceleration();
	replay(bias, 0, 0);
	replay(bias, 0, .002f);
	replay(bias, 16, .002f);
	replay(large, 16, .002f);
	puts("magnetic calibration and accelerometer checks passed");
}
