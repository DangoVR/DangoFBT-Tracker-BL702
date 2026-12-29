#include <assert.h>
#include <stdio.h>
#include "../fork/tracker/src/sensor/motion_state.h"
#include "../fork/tracker/src/sensor/sensor_timing.h"

static int reads;
static float sample;
static float read_temp(void)
{
	reads++;
	return sample;
}

static void check_temperature(void)
{
	float temp = 0;
	int64_t last = -1000;
	sample = 22.5f;
	for (int ms = 0; ms < 1000; ms += 6) {
		assert(sensor_poll_temperature(ms, read_temp, &last, &temp) == (ms % 42 == 0));
	}
	assert(reads == 24 && last == 966 && temp == 22.5f);
	const float errors[] = {NAN, INFINITY, 999.0f};
	for (int i = 0; i < 3; ++i) {
		sample = errors[i];
		assert(!sensor_poll_temperature(1006 + i, read_temp, &last, &temp));
		assert(last == 966 && temp == 22.5f);
	}
	sample = 0;
	assert(sensor_poll_temperature(1009, read_temp, &last, &temp));
	assert(last == 1009 && temp == 0 && reads == 28);
}

static void check_motion(void)
{
	struct sensor_rest_evidence e = {.accel_valid = true};
	const float ref[4] = {.5f, -.5f, .5f, .5f};
	for (int i = -180000; i <= 180000; ++i) {
		float half = i * (DEG_TO_RAD / 2000.0f);
		float turn[4] = {cosf(half), 0, sinf(half), 0};
		float q[4];
		q_multiply(ref, turn, q);
		if (i & 1) for (int j = 0; j < 4; j++) q[j] = -q[j];
		struct motion_delta d = sensor_motion_delta(ref, q);
		/* The two formulas can round differently exactly at a threshold. */
		if (i != 600 && i != -600) assert(sensor_motion_is_quiet(0, d, &e) == (i > -600 && i < 600));
		if (i != 1200 && i != -1200) assert(sensor_motion_is_active(0, d, &e) == (i < -1200 || i > 1200));
	}
	struct motion_delta still = sensor_motion_delta(ref, ref);
	assert(!sensor_motion_is_quiet(.25f, still, &e));
	assert(!sensor_motion_is_active(1.2f * 1.2f, still, &e));
	assert(sensor_motion_is_active(1.21f * 1.21f, still, &e));
	e.accel_deviation_squared_m2_s4 = 1;
	assert(sensor_motion_is_active(0, still, &e));
	e.accel_valid = false;
	assert(!sensor_motion_is_active(0, still, &e) && !sensor_motion_is_quiet(0, still, &e));
	assert(sensor_motion_freshness_ms(.0025f, 6) == 22);
	assert(sensor_motion_freshness_ms(.01f, 6) == 30);
	assert(sensor_motion_freshness_ms(.01f, 33) == 76);
	assert(sensor_motion_freshness_ms(.01f, 100) == 210);
	assert(!sensor_motion_freshness_ms(NAN, 6) && !sensor_motion_freshness_ms(0, 6));
}

int main(void)
{
	check_motion();
	check_temperature();
	puts("Motion thresholds, freshness and temperature polling passed");
}
