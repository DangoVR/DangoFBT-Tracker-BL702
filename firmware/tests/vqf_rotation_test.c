/* Independent ideal IMU trace. Rotate the Earth vectors into the sensor frame
 * with Rodrigues' formula and compare against the prescribed axis-angle pose. */
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include "vqf_profile.h"

static const double pi = 3.14159265358979323846;

static void to_sensor(const double axis[3], double angle, const double earth[3], float sample[3])
{
    const double c = cos(angle), s = sin(angle);
    double dot = 0;
    for (int i = 0; i < 3; i++) dot += axis[i] * earth[i];
    for (int i = 0; i < 3; i++) {
        int j = (i + 1) % 3, k = (i + 2) % 3;
        double cross = axis[j] * earth[k] - axis[k] * earth[j];
        sample[i] = (float)(c * earth[i] - s * cross + (1 - c) * dot * axis[i]);
    }
}

static double error_deg(const float q[4], const double axis[3], double angle)
{
    double norm2 = 0;
    for (int i = 0; i < 4; i++) norm2 += (double)q[i] * q[i];
    assert(fabs(norm2 - 1) < 0.0001);
    double chord2 = 0, inverse2 = 0;
    for (int i = 0; i < 4; i++) {
        double actual = q[i] / sqrt(norm2);
        double expected = i ? axis[i - 1] * sin(0.5 * angle) : cos(0.5 * angle);
        chord2 += (actual - expected) * (actual - expected);
        inverse2 += (actual + expected) * (actual + expected);
    }
    return (720 / pi) * asin(0.5 * sqrt(fmin(chord2, inverse2)));
}

int main(void)
{
    const double gravity[] = {0, 0, 9.81}, field[] = {0, 24, 41};
    const double axes[][3] = {{0, 0, 1}, {1, 0, 0}, {1 / sqrt(14), 2 / sqrt(14), 3 / sqrt(14)}};
    double peak[3] = {0};
    const unsigned count = sizeof(axes) / sizeof(axes[0]);
    for (unsigned trial = 0; trial < 2 * count; ++trial) {
        const double *axis = axes[trial % count];
        const unsigned ratio = trial < count ? 2 : 4;
        const unsigned hz = 120 * ratio;
        vqf_params_t params;
        vqf_state_t state = {0};
        vqf_coeffs_t coeff = {0};
        vqf_output_t observer = {0};
        vqf_tracker_params(&params);
        initVqf(&params, &state, &coeff, 1.f / hz, 1.f / 120, 1.f / 60);
        initOutputObserver(&observer, &state, &coeff);
        double previous = 0;
        for (unsigned i = 1; i <= 24 * hz; ++i) {
            /* Rest, turn through 360 degrees, reverse, then settle. */
            double t = (double)i / hz - 5;
            double angle = t > 0 && t < 16 ? pi * (1 - cos(pi * t / 8)) : 0;
            float gyr[3], acc[3], mag[3], q[3][4];
            for (int j = 0; j < 3; j++) gyr[j] = (float)(hz * (angle - previous) * axis[j]);
            previous = angle;
            updateGyr(&params, &state, &coeff, gyr);
            if (i % ratio == 0) {
                to_sensor(axis, angle, gravity, acc);
                updateAcc(&params, &state, &coeff, acc);
                updateOutputObserver(&observer, &state, &coeff, acc);
            }
            if (i % (2 * ratio) == 0) {
                to_sensor(axis, angle, field, mag);
                updateMag(&params, &state, &coeff, mag);
            }
            getQuat6D(&state, q[0]);
            getOutputQuat6D(&observer, &state, q[1]);
            getQuat9D(&state, q[2]);
            for (int j = 0; j < 3; j++) {
                double err = error_deg(q[j], axis, angle);
                assert(isfinite(err));
                peak[j] = fmax(peak[j], err);
            }
        }
    }
    printf("Ideal rotation peak error (degrees): 6D %.6f, observer %.6f, 9D %.6f\n", peak[0], peak[1], peak[2]);
    for (int i = 0; i < 3; i++) assert(peak[i] < 0.01);
    return 0;
}
