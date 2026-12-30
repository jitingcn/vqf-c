// SPDX-License-Identifier: MIT
#include <assert.h>
#include <stdio.h>
#include <stdint.h>

static uint64_t hit_lp, hit_mul, hit_inv, hit_div;
#define VQF_EXACT_HIT(kind) (++hit_##kind)
#include "../../src/vqf.c"

static uint64_t seed = 0x8d1ea21f;

static uint64_t rnd(void)
{
    seed ^= seed << 13;
    seed ^= seed >> 7;
    seed ^= seed << 17;
    return seed;
}

static double f64(uint64_t n)
{
    double x;
    memcpy(&x, &n, sizeof x);
    return x;
}

static float f32(uint32_t n)
{
    float x;
    memcpy(&x, &n, sizeof x);
    return x;
}

static void ratio(double a, double det)
{
    uint64_t d = (vqf_bits64(det) & VQF_FRAC) | VQF_UNIT;
    float x = vqf_quot(a, det, d, vqf_seed(d)), y = (float)(a / det);
    assert((isnan(x) && isnan(y)) || vqf_bits32(x) == vqf_bits32(y));
}

static void product(double b0, float x)
{
    double b[3] = {b0, b0 * 2, b0}, p, t;
    if (vqf_products(vqf_lp_coefficient(b), x, &p, &t)) {
        assert(vqf_bits64(p) == vqf_bits64(b0 * (double)x));
        assert(vqf_bits64(t) == vqf_bits64(b[1] * (double)x));
        ++hit_lp;
    } else {
        ++hit_mul;
    }
}

static double random_normal(unsigned start, unsigned count)
{
    uint64_t sign_fraction = rnd() & (VQF_FRAC | (UINT64_C(1) << 63));
    return f64(sign_fraction | ((start + rnd() % count) << 52));
}

int main(void)
{
    for (int i = 0; i < 3000000; ++i) {
        double b0 = random_normal(200, 1601);
        uint32_t sign_fraction = (uint32_t)rnd() & 0x807fffffU;
        float x = f32(sign_fraction | ((1 + rnd() % 254) << 23));
        product(b0, x);
        double d = random_normal(1000, 48);
        ratio(x, d);
        ratio(random_normal(1000, 48), d);
        /* Place the quotient at a float rounding midpoint or next to it. */
        double mid = 1.0 + ((double)(rnd() % 8388608) * 2 + 1) * 0x1p-24;
        ratio(1.0, 1.0 / mid);
    }
    double b[3] = {1., 2., 1.}, p, t;
    for (unsigned i = 0; i < 12; i++) {
        float x = f32((uint32_t[]){0, 0x80000000, 1, 0x7fffff, 0x800000, 0x7f7fffff, 0x3f800000, 0x3f800001,
                                   0x3fc00000, 0xbf800000, 0x3fffffff, 0xff7fffff}[i]);
        for (unsigned j = 0; j < 9; j++) {
            double y = (double[]){
                1.,      -1.,      0x1.0000000000001p-2, 0x1.fffffffffffffp-2, 0x1p-823, 0x1p777, 0x1p-900,
                0x1p900, 0x1p-1074}[j];
            product(y, x);
            ratio(x, y);
        }
    }
    /* Opposite ties in the low bit of the binary64 product. */
    product(0x1.0000000000001p0, 1.5f);
    product(0x1.0000000000003p0, 1.5f);
    ratio(1., INFINITY);
    ratio(-INFINITY, 1.);
    ratio(1., NAN);
    ratio(NAN, 1.);
    ratio(0x1p-1074, 1.);
    ratio(-1., 0.);
    ratio(0., -0.);
    ratio(0x1.ffffffp0, 1.);
    ratio(0x1.000001p0, 1.);
    assert(hit_lp && hit_mul && hit_inv && hit_div);
    b[2] = 0.;
    assert(!vqf_lp_coefficient(b));
    b[2] = 1;
    b[1] = 0;
    assert(!vqf_lp_coefficient(b));
    b[1] = 2;
    assert(!vqf_products(vqf_lp_coefficient(b), INFINITY, &p, &t));
    assert(!vqf_products(vqf_lp_coefficient(b), NAN, &p, &t));
    printf("PASS products %llu/%llu and quotients %llu/%llu (accepted/fallback)\n",
           (unsigned long long)hit_lp, (unsigned long long)hit_mul, (unsigned long long)hit_inv,
           (unsigned long long)hit_div);
}
