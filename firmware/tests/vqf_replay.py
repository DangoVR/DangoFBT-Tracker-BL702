"""Compare the mixed-precision VQF core with the bundled baseline or a local Git revision."""
from pathlib import Path
import subprocess
import sys
import tempfile

root = Path(__file__).resolve().parents[2]
src = Path('firmware/fork/tracker/vqf-c/src')
profile = root / 'firmware/fork/tracker/src/sensor/fusion/vqf/vqf_profile.h'

replay = r"""
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include "vqf_profile.h"

_Static_assert(sizeof(vqf_real_t) == 4 && sizeof(vqf_double_t) == 8, "mixed precision required");

static void emit(const void *data, size_t size)
{
    assert(fwrite(data, size, 1, stdout) == 1);
}

static void run_trace(float dt, bool tuned, bool timestamps, unsigned ratio)
{
    vqf_params_t params;
    vqf_state_t state = {0};
    vqf_coeffs_t coeff = {0};
    vqf_output_t observer = {0};
    if (tuned) vqf_tracker_params(&params);
    else init_params(&params);
    initVqf(&params, &state, &coeff, dt, ratio*dt, 2*ratio*dt);
    initOutputObserver(&observer, &state, &coeff);
    unsigned rest = 0, transitions = 0;
    uint64_t stamp = 1;
    /* Keep physical rest intervals constant when doubling the gyro ODR. */
    unsigned samples = 12000 * ratio;
    for (unsigned i = 0; i < samples; ++i) {
        bool prior = getRestDetected(&state);
        float t = dt*i;
        bool moving = dt < .002f ? ((i >= 3000 && i < 5000) || i >= 20000) : (i/(1500*ratio)) % 2;
        float speed = moving ? 1.4f*sinf(1.25f*t) : 0.f;
        float gyro[3] = {speed, .3f*speed, .6f*speed + .001f};
        float acc[3] = {.8f*speed, .4f*speed, 9.81f + .7f*speed};
        float mag[3] = {24.f + speed, i/2000%2 ? 72.f : 7.f, 41.f};
        if (timestamps) {
            // Exercise coefficient adaptation, near-Nyquist bypass and repeated timestamps.
            if (i == 4100) setTauAcc(&params, &state, &coeff, dt*.25f);
            if (i == 4180) setTauAcc(&params, &state, &coeff, 3.294f);
            if (i == 9100) setTauAcc(&params, &state, &coeff, .35f);
            if (i == 16000) setTauAcc(&params, &state, &coeff, 2.6f);
            if (i%97) stamp += (unsigned)(dt*1e6f) + i%101 - 50;
            updateGyrTs(&params, &state, &coeff, gyro, stamp);
        } else updateGyr(&params, &state, &coeff, gyro);
        if (!(i%ratio)) {
            if (timestamps) updateAccTs(&params, &state, &coeff, acc, stamp);
            else updateAcc(&params, &state, &coeff, acc);
            updateOutputObserver(&observer, &state, &coeff, acc);
        }
        if (!(i%(2*ratio))) {
            if (timestamps) updateMagTs(&params, &state, &coeff, mag, stamp);
            else updateMag(&params, &state, &coeff, mag);
        }

        float result[16];
        getOutputQuat6D(&observer, &state, result);
        getQuat9D(&state, result+4);
        getQuat6D(&state, result+8);
        result[15] = getBiasEstimate(&state, &coeff, result+12);
        for (int j=0; j<16; j++) assert(isfinite(result[j]));
        for (int q=0; q<12; q+=4) {
            float norm = 0;
            for (int j=q; j<q+4; j++) norm += result[j]*result[j];
            assert(fabsf(norm-1.f)<.001f);
        }
        rest += getRestDetected(&state);
        transitions += prior != getRestDetected(&state);
        emit(result, sizeof(result));
        emit(state.biasP, sizeof(state.biasP));
        emit(&state.restDetected, sizeof(state.restDetected));
        emit(&state.magDistDetected, sizeof(state.magDistDetected));
        if (!(i%100)) {
            emit(state.accLpState, sizeof(state.accLpState));
            emit(state.motionBiasEstRLpState, sizeof(state.motionBiasEstRLpState));
            emit(state.motionBiasEstBiasLpState, sizeof(state.motionBiasEstBiasLpState));
            emit(state.restGyrLpState, sizeof(state.restGyrLpState));
            emit(state.restAccLpState, sizeof(state.restAccLpState));
            emit(state.magNormDipLpState, sizeof(state.magNormDipLpState));
            emit(observer.lp, sizeof(observer.lp));
        }
    }
    assert(rest > 100 && rest < samples - 100 && transitions >= 4);
}

static void scalar(void)
{
    for (int mode = 0; mode < 3; ++mode) {
        double b[3], a[2], z[3];
        float dt = .01f, tau = mode == 1 ? .001f : .15f;
        initScalarFilter(tau, dt, b, a, z);
        if (mode == 2) b[2] = b[0]*.75; // Caller-supplied asymmetric numerator.
        for (int i = 0; i < 1000; ++i) {
            float x = (i%17 - 8)*.125f;
            float y = updateScalarFilter(x, tau, dt, b, a, z);
            assert(isfinite(y));
            if (mode == 1) assert(y == x);
            emit(&y, sizeof(y));
            emit(z, sizeof(z));
        }
    }
}

int main(void)
{
    scalar();
    run_trace(.005f, false, false, 2);
    run_trace(1.f/237.2f, true, false, 2);
    run_trace(1.f/240.f, true, true, 2);
    run_trace(.001f, true, false, 2);
    run_trace(1.f/474.4f, true, false, 4);
    run_trace(1.f/480.f, true, true, 4);
}
"""


def run(revision=None, flags=()):
    source = src
    if revision == '--baseline':
        source = Path('firmware/tests/reference/vqf')
        revision = None
    if revision and subprocess.run(['git', 'cat-file', '-e', f'{revision}:{src}'],
                                   cwd=root, stderr=subprocess.DEVNULL).returncode:
        source = Path('port/fork/tracker/vqf-c/src')
    with tempfile.TemporaryDirectory() as tmp:
        for name in ('vqf.h', 'vqf.c'):
            path = source / name
            content = (subprocess.check_output(['git', 'show', f'{revision}:{path}'], cwd=root)
                       if revision else (root / path).read_bytes())
            (Path(tmp) / name).write_bytes(content)
        if b'"vqf_mul.h"' in (Path(tmp) / 'vqf.c').read_bytes():
            (Path(tmp) / 'vqf_mul.h').write_bytes((root / src / 'vqf_mul.h').read_bytes())
        # Both cores receive exactly the same tracker tuning and input sequence.
        (Path(tmp) / 'vqf_profile.h').write_bytes(profile.read_bytes())
        (Path(tmp) / 'motion.c').write_text(replay)
        subprocess.run(['cc', '-O2', *flags, '-std=gnu11', '-I.', '-DVQF_OUTPUT_OBSERVER',
                        '-DVQF_OUTPUT_TAU_ACC=3.264f', 'motion.c', 'vqf.c', '-lm', '-o', 'motion'],
                       cwd=tmp, check=True)
        return subprocess.check_output(['./motion'], cwd=tmp)


def compare(before, after, label):
    if before != after:
        mismatch = next((i for i, (a, b) in enumerate(zip(before, after)) if a != b),
                        min(len(before), len(after)))
        raise SystemExit(f'VQF replay differs from {label} at byte {mismatch}')


if __name__ == '__main__':
    reference = sys.argv[1] if len(sys.argv) > 1 else '--baseline'
    split = ('-ffp-contract=off', '-fno-fast-math')
    exact = run(flags=(*split, '-DVQF_EXACT_LP', '-DVQF_EXACT_MEAN', '-DVQF_EXACT_INV'))
    compare(run(flags=split), exact, 'native mixed precision')
    if reference == '--self-test':
        print('VQF replay passed (192,000 IMU samples and 3,000 scalar inputs, native and Exact)')
    else:
        label = 'the bundled baseline' if reference == '--baseline' else reference
        compare(run(reference, split), exact, f'{label} without FMA')
        print(f'192,000 VQF samples and 3,000 scalar inputs match {label} byte for byte '
              '(6D, observer, 9D, bias, covariance, rest, magnetic flags and filter state)')
