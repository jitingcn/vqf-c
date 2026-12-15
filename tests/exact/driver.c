// SPDX-License-Identifier: MIT
#include "replay.h"
#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <math.h>

static uint64_t num_lp, num_mul, num_inv, num_div;
#define VQF_EXACT_HIT(kind) (++num_##kind)
#include "../../src/vqf.c"

/* One copy per dynamic library; initialize all padding before comparing. */
typedef struct {
    vqf_state_t s;
    vqf_params_t p;
    vqf_coeffs_t c;
#ifdef VQF_OUTPUT_OBSERVER
    vqf_output_t obs;
    float qo[4];
#endif
    float q[12], bias[3], sd, deviations[2];
    vqf_double_t b[3], a[2], z[3];
    float scalar;
} snapshot;
static snapshot w;
static unsigned rate;
static uint64_t clock_us;

static void observe(void)
{
    getQuat3D(&w.s, w.q);
    getQuat6D(&w.s, w.q + 4);
    getQuat9D(&w.s, w.q + 8);
    w.sd = getBiasEstimate(&w.s, &w.c, w.bias);
    getRelativeRestDeviations(&w.p, &w.s, w.deviations);
#ifdef VQF_OUTPUT_OBSERVER
    getOutputQuat6D(&w.obs, &w.s, w.qo);
#endif
    for (int j = 0; j < 12; j++) {
        if (!isfinite(w.q[j])) {
            abort();
        }
    }
}

static const void *advance(enum operation op, int i, unsigned hz, float v[3], bool ts)
{
    vqf_state_t *s = &w.s;
    vqf_params_t *p = &w.p;
    vqf_coeffs_t *c = &w.c;
    if (op == INIT) {
        memset(&w, 0, sizeof w);
        rate = hz;
        clock_us = 0;
        init_params(p);
        initVqf(p, s, c, 1.f / hz, 2.f / hz, 1.f / 50);
        initScalarFilter(.25f, 1.f / hz, w.b, w.a, w.z);
#ifdef VQF_OUTPUT_OBSERVER
        initOutputObserver(&w.obs, s, c);
#endif
    } else if (op == GYRO) {
        if (ts) {
            if (i % 571 != 0) {
                clock_us += 1000000 / rate + (i % 9) - 4;
            }
            if (i == 4500) {
                clock_us += 11000000;
            }
            updateGyrTs(p, s, c, v, clock_us);
        } else {
            updateGyr(p, s, c, v);
        }
    } else if (op == ACCEL) {
        if (ts) {
            updateAccTs(p, s, c, v, clock_us);
        } else {
            updateAcc(p, s, c, v);
        }
#ifdef VQF_OUTPUT_OBSERVER
        updateOutputObserver(&w.obs, s, c, v);
#endif
    } else if (op == MAG) {
        if (ts) {
            updateMagTs(p, s, c, v, clock_us);
        } else {
            updateMag(p, s, c, v);
        }
    } else if (op == CHANGE) {
        switch (i % 12) {
            case 0:
                setTauAcc(p, s, c, 0.17f);
                break;
            case 1:
                setTauAcc(p, s, c, 4.337983f);
                break;
            case 2:
                setMotionBiasEstEnabled(p, s, false);
                break;
            case 3:
                setRestBiasEstEnabled(p, s, false);
                break;
            case 4:
                setMotionBiasEstEnabled(p, s, true);
                break;
            case 5:
                setRestBiasEstEnabled(p, s, true);
                break;
            case 6:
                setMagDistRejectionEnabled(p, s, false);
                break;
            case 7:
                setMagDistRejectionEnabled(p, s, true);
                break;
            case 8:
                setTauMag(p, c, 10.f);
                setMagRef(s, 43.f, -.8f);
                break;
            case 9:
                setBiasEstimate(s, v, .0006f);
                break;
            case 10:
                setRestDetectionThresholds(p, 1.5f, .45f);
                break;
            case 11:
                resetState(p, s, c);
                break;
        }
    } else if (op == SCALAR) {
        w.scalar = updateScalarFilter(v[0], .25f, 1.f / rate, w.b, w.a, w.z);
    }
    observe();
    return &w;
}

static void check_coverage(void)
{
#if defined(VQF_EXACT_LP) && !defined(VQF_SINGLE_PRECISION)
    assert(num_lp);
#else
    assert(!num_lp && !num_mul);
#endif
#if (defined(VQF_EXACT_INV) || defined(VQF_EXACT_MEAN)) && !defined(VQF_SINGLE_PRECISION)
    assert(num_inv && num_div);
#else
    assert(!num_inv && !num_div);
#endif
    printf("LP %llu/%llu, quotients %llu/%llu (accepted/fallback)\n", (unsigned long long)num_lp,
           (unsigned long long)num_mul, (unsigned long long)num_inv, (unsigned long long)num_div);
}

const struct replay_driver driver = {sizeof w, advance, check_coverage};
