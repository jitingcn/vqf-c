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

#ifdef VQF_BOUNDED_OSCILLATION_REST
static void check_inertial_filters(void)
{
    vqf_params_t p;
    vqf_state_t s;
    vqf_coeffs_t c;
    init_params(&p);
    p.tauAcc = 1;
    initVqf(&p, &s, &c, 1.f/480, 1.f/120, 1.f/50);

    updateAcc(&p, &s, &c, (float[]){0, 0, 0});
    assert(s.earth.count == 0 && s.motion.count == 0 && s.restAccLpState.count == 0);

    /* All 14 channels start together here, so one direct-form bank is sufficient. */
    vqf_double_t b[3], a[2], z[28] = {NAN, NAN};
    float y[14] = {0};
    filterCoeffs(p.tauAcc, c.accTs, b, a);
    for (int n = 0; n < 1400; ++n) {
        float tau = n == 23 ? .6f : n == 211 ? 2.f : n == 502 ? .4f :
                    n == 770 ? 0.f : n == 771 ? .25f : n == 990 ? .001f :
                    n == 995 ? .5f : p.tauAcc;
        if (tau != p.tauAcc) {
            vqf_double_t nextB[3], nextA[2];
            filterCoeffs(tau, c.accTs, nextB, nextA);
            if (!isnan(z[0])) {
                for (int i = 0; i < 14; ++i) {
                    vqf_double_t before[2], after[2];
                    filterInitialState(y[i], b, a, before);
                    filterInitialState(y[i], nextB, nextA, after);
                    z[2*i] += after[0] - before[0];
                    z[2*i+1] += after[1] - before[1];
                }
            }
            memcpy(b, nextB, sizeof b);
            memcpy(a, nextA, sizeof a);
            setTauAcc(&p, &s, &c, tau);
        }
        float t = .017f*n, u = cosf(t), w = sinf(t), f = cosf(.7f*t), g = sinf(.7f*t);
        float x[14] = {u, -w*f, w*g, w, u*f, -u*g, 0, g, f, 0, 0, u*3, -9.81f*w, 9.81f*u};
        for (int r = 0; r < 2; ++r) {
            for (int j = 0; j < 3; ++j) {
                x[9+r] += x[3*r+j]*(.002f*(j+1));
            }
        }
        inertial_lp(x, 11, c.accTs, p.tauAcc, &c.motionLp, s.motion.axis, &s.motion.count, s.motion.last);
        inertial_lp(x+11, 3, c.accTs, p.tauAcc, &c.motionLp, s.earth.axis, &s.earth.count, s.lastAccLp);
        filterVec(x, 14, p.tauAcc, c.accTs, b, a, z, y);
        for (int i = 0; i < 11; ++i) {
            assert(fabsf(s.motion.last[i] - y[i]) < (i < 9 ? 2e-5f : 5e-7f));
        }
        for (int i = 0; i < 3; ++i) {
            assert(fabsf(s.lastAccLp[i] - y[11+i]) < 2e-5f);
        }
    }

    const float acc[3] = {0, 0, 9.81f};
    setMotionBiasEstEnabled(&p, &s, false);
    assert(s.motion.count == 0 && s.motion.last[9] == 0);
    updateAcc(&p, &s, &c, acc);
    assert(s.motion.count == 1 && s.earth.count == -1);
    setTauAcc(&p, &s, &c, .25f);
    updateAcc(&p, &s, &c, acc);
    assert(s.motion.count == 2 && s.earth.count == -1);
    setMotionBiasEstEnabled(&p, &s, true);
    assert(s.motion.count == 0 && s.motion.axis[0].level == 0);
    updateAcc(&p, &s, &c, acc);
    resetState(&p, &s, &c);
    assert(s.motion.count == 0 && s.earth.count == 0 && s.lastAccLp[2] == 0);
}

static void check_rest_filters(void)
{
    vqf_params_t p;
    vqf_state_t s;
    vqf_coeffs_t c;
    init_params(&p);
    p.restFilterTau = 1.f / 128;
    initVqf(&p, &s, &c, 1.f / 256, 1.f / 32, 1.f / 50);

    float g[3] = {.01f, 0, 0}, a[3] = {0, 0, 9};
    updateGyr(&p, &s, &c, g);
    updateAcc(&p, &s, &c, a);
    assert(s.restLastGyrLp[0] == g[0] && s.restLastAccLp[2] == a[2]);
    g[0] = 0;
    a[2] = 11;
    updateGyr(&p, &s, &c, g);
    updateAcc(&p, &s, &c, a);
    assert(s.restLastGyrLp[0] == .005f && s.restGyrLpState.count == -1);
    assert(s.restLastAccLp[2] == 11 && s.profileAcc[2] == 10);
    updateGyr(&p, &s, &c, g);
    assert(s.restLastGyrLp[0] > 0 && s.restLastGyrLp[0] < .005f);

    setRestBiasEstEnabled(&p, &s, false);
    setRestBiasEstEnabled(&p, &s, true);
    updateGyr(&p, &s, &c, g);
    updateAcc(&p, &s, &c, a);
    assert(s.restLastGyrLp[0] == 0 && s.profileGyr[0] == 0 && s.profileAcc[2] == 11);
}
#endif

static void check_coverage(void)
{
#ifdef VQF_BOUNDED_OSCILLATION_REST
    assert(w.s.profileActive && w.s.restDetected && w.s.turn.hold > 0);
    check_rest_filters();
#endif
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
#ifdef VQF_BOUNDED_OSCILLATION_REST
    check_inertial_filters();
#endif
}

const struct replay_driver driver = {sizeof w, advance, check_coverage};
