// SPDX-License-Identifier: MIT
#pragma once
#include <stddef.h>
#include <stdbool.h>

enum operation { INIT, GYRO, ACCEL, MAG, CHANGE, SCALAR };

struct replay_driver {
    size_t size;
    const void *(*advance)(enum operation op, int i, unsigned hz, float v[3], bool timestamps);
    void (*check_coverage)(void);
};
