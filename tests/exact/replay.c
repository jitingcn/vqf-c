// SPDX-License-Identifier: MIT
#include "replay.h"
#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <math.h>
#include <dlfcn.h>
#include <string.h>

static const struct replay_driver *ref, *opt;
static unsigned count;

static void call(enum operation op, int i, unsigned hz, float *v, bool ts)
{
    const unsigned char *a = ref->advance(op, i, hz, v, ts);
    const unsigned char *b = opt->advance(op, i, hz, v, ts);
    if (memcmp(a, b, ref->size)) {
        size_t j = 0;
        while (a[j] == b[j]) {
            j++;
        }
        fprintf(stderr, "mismatch rate=%u i=%d op=%d offset=%zu %02x %02x\n", hz, i, op, j, a[j], b[j]);
        exit(1);
    }
    ++count;
}

static const struct replay_driver *load(const char *file)
{
    void *p = dlopen(file, RTLD_NOW | RTLD_LOCAL);
    const struct replay_driver *driver = p ? dlsym(p, "driver") : NULL;
    if (!driver) {
        fprintf(stderr, "%s: %s\n", file, dlerror());
        exit(2);
    }
    return driver;
}

int main(int argc, char **argv)
{
    if (argc != 3) {
        return 2;
    }
    ref = load(argv[1]);
    opt = load(argv[2]);
    if (ref->size != opt->size) {
        return 3;
    }
    /* Four rates and a fifth run with mode changes, resets and a scalar filter. */
    for (int r = 0; r < 5; r++) {
        unsigned hz = (unsigned[]){200, 400, 800, 1600, 400}[r];
        bool ts = r >= 2;
        float zero[3] = {0}, tiny[3] = {1e-23f, 0, 0}, bias[3] = {.001f, -.002f, .003f};
        call(INIT, 0, hz, zero, ts);
        for (int i = 1; i <= (int)hz * 120; i++) {
            float t = (float)i / hz, s = sinf(t * 3.17f), c = cosf(t * 4.32f);
            int rest = (i / hz) % 16 < 5;
            float g[3] = {rest ? .001f : 1.2f * s, rest ? 0.f : c * .48f, rest ? -.002f : .8f};
            float acc[3] = {rest ? 0.f : 2 * s, rest ? 0.f : 1.5f * c,
                            rest ? 9.81f : (i / hz % 19 == 9 ? -9.81f : 9.81f + .75f * s)};
            float m[3] = {23 + 5 * s, 10 * c, (i / hz % 9 == 7 ? 140.f : 35.f)};
            call(GYRO, i, hz, i % 719 == 0 ? zero : g, ts);
            if (i % 2 == 0) {
                call(ACCEL, i, hz, i % 803 == 0 ? zero : acc, ts);
            }
            if (i % (hz / 50) == 0) {
                call(MAG, i, hz, i % 347 == 0 ? tiny : i % 329 == 0 ? zero : m, ts);
            }
            if (r == 4) {
                if (i % 1000 == 0) {
                    call(CHANGE, i / 1000, hz, bias, ts);
                }
                call(SCALAR, i, hz, g, ts);
            }
        }
    }
    /* Sustained reversals followed by a 6-degree yaw turn during bounded rest. */
    const unsigned hz = 100;
    float acc[3] = {0, 0, 9.81f};
    call(INIT, 0, hz, acc, false);
    for (int i = 0; i < 14500; ++i) {
        float yaw = i % 100 < 50 ? 0.5f : -0.5f;
        if (i >= 12500 && i < 13500) {
            yaw += 0.6f;
        }
        float g[3] = {0, 0, yaw * 0.01745329252f};
        call(GYRO, i, hz, g, false);
        if (i % 2 == 0) {
            call(ACCEL, i, hz, acc, false);
        }
    }
    opt->check_coverage();
    printf("PASS %u complete snapshots, %zu bytes each\n", count, ref->size);
}
