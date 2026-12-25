// Exercise the same integer path as the BL702 using the host FPU as a reference.
#include <assert.h>
#include <math.h>
#include <string.h>
#include "../fork/tracker/vqf-c/src/vqf_mul.h"

static uint64_t random_bits(void)
{
    static uint64_t bits = UINT64_C(0x6a09e667f3bcc909);
    bits ^= bits << 13;
    bits ^= bits >> 7;
    bits ^= bits << 17;
    return bits;
}

static double from_bits(uint64_t bits)
{
    double x;
    memcpy(&x, &bits, sizeof(x));
    return x;
}

static void compare(double a, double b)
{
    double expected = a * b;
    double actual = vqf_mul(a, b);
    assert(!memcmp(&expected, &actual, sizeof(double)) || (isnan(expected) && isnan(actual)));
}

int main(void)
{
    const double cases[] = {
        0.0, -0.0, INFINITY, -INFINITY, NAN, DBL_MIN, DBL_TRUE_MIN, DBL_MAX,
        1.0, 2.0, -0.5, 0x1.fffffffffffffp-1, 0x0.fffffffffffffp-1022,
        0x1.0000000000001p0, 0x1.0000000000003p0, 1.5, 1.25, 0x1.0000001p0,
    };
    for (unsigned i = 0; i < sizeof(cases) / sizeof(*cases); ++i)
        for (unsigned j = 0; j < sizeof(cases) / sizeof(*cases); ++j)
            compare(cases[i], cases[j]);

    /* Cover every pair of encoded exponents, including transitions between
     * exceptional operands, subnormal products and ordinary multiplication. */
    for (uint64_t i = 0; i < 2048; ++i) {
        for (uint64_t j = 0; j < 2048; ++j) {
            uint64_t fraction = (UINT64_C(1) << 52) - 1;
            double a = from_bits((i << 52) | (random_bits() & fraction));
            double b = from_bits((j << 52) | (random_bits() & fraction));
            compare(a, b);
        }
    }
    for (unsigned i = 0; i < 1000000; ++i) {
        double a = from_bits(random_bits()), b = from_bits(random_bits());
        compare(a, b);
        compare(a, 1.5); // Includes halfway products with both rounding directions.
        compare(a, -0.000017328124);
    }
    return 0;
}
