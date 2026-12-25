// SPDX-License-Identifier: MIT
#ifndef VQF_MUL_H
#define VQF_MUL_H

#include <float.h>
#include <stdint.h>

/*
 * BL702 has an RV32 multiplier but no double FPU. The toolchain's generic
 * soft double multiply splits the operands into 16-bit pieces. Use four
 * widening 32-bit products for normal finite values in the filter loop.
 * As in libgcc, round once to nearest, ties to even. Leave exceptional
 * operands and non-normal results to the original software operation.
 */
_Static_assert(sizeof(double) == 8 && DBL_MANT_DIG == 53 && DBL_MAX_EXP == 1024,
               "VQF multiply requires binary64");

static __attribute__((noinline, const)) double vqf_mul(double x, double y)
{
    uint64_t a, b;
    __builtin_memcpy(&a, &x, sizeof(a));
    __builtin_memcpy(&b, &y, sizeof(b));
    unsigned ea = (a >> 52) & 2047u, eb = (b >> 52) & 2047u;
    if (ea - 1u >= 2046u || eb - 1u >= 2046u)
        return x * y;

    /* Split each 53-bit significand into 21 high and 32 low bits. */
    uint32_t ah = ((a >> 32) & 0xfffffu) | 0x100000u, al = (uint32_t)a;
    uint32_t bh = ((b >> 32) & 0xfffffu) | 0x100000u, bl = (uint32_t)b;
    uint64_t low = (uint64_t)al * bl;
    uint64_t mid = (uint64_t)ah * bl + (uint64_t)bh * al + (low >> 32);
    uint64_t high = (uint64_t)ah * bh + (mid >> 32);

    /* Bit 105 or 104 leads the exact product. Discard 53 or 52 bits. */
    unsigned carry = high >> 41;
    unsigned exponent = ea + eb - 1023u + carry;
    if (exponent - 1u >= 2046u)
        return x * y;
    /* Constant shifts avoid a call to the RV32 variable 64-bit shift helper. */
    uint64_t sig = carry ? (high << 11) | ((uint32_t)mid >> 21)
                         : (high << 12) | ((uint32_t)mid >> 20);
    uint32_t tail = (uint32_t)mid << (12u - carry);
    if ((tail >> 31) && ((tail << 1) || (uint32_t)low || (sig & 1u)))
        sig++;

    /* Add the implicit leading bit and any rounding carry into the exponent. */
    uint64_t bits = ((a ^ b) & (UINT64_C(1) << 63)) |
                    (((uint64_t)(exponent - 1u) << 52) + sig);
    double result;
    __builtin_memcpy(&result, &bits, sizeof(result));
    return result;
}
#endif
