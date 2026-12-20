/* SPDX-License-Identifier: MIT */
#pragma once

#include <stdbool.h>
#include <stdint.h>

/* Gyro validity detector (pure integer C, header only; compiled on the host by
 * tests/test_imu_gyro_check.py). A gyro that is switched off, stuck or saturated reports
 * garbage that looks like data (observed: a constant +-498 dps triple at +-500 dps range).
 * A sample is bad when any axis is at >= 95% of full scale, or when the raw gyro triple repeats
 * identically for IMU_GYRO_STUCK_SAMPLES samples while the accelerometer still changes. The gyro
 * is valid again after IMU_GYRO_RECOVER_SAMPLES consecutive good samples. Every sample taken while
 * the gyro is not valid counts in bad_total, so a consumer can reject a window whose bad_total
 * differs between its two snapshots. */
enum {
    IMU_GYRO_SAT_RAW = 31130,        // 95% of 32768
    IMU_GYRO_STUCK_SAMPLES = 50,     // 0.25 s at 200 Hz
    IMU_GYRO_RECOVER_SAMPLES = 20,   // 0.1 s at 200 Hz
};

typedef struct {
    int16_t last_g[3], last_a[3];
    uint16_t same;       // consecutive samples with an identical gyro triple (saturating)
    uint16_t good;       // consecutive good samples (saturating)
    bool accel_moved;    // the accel changed at least once during the identical-gyro run
    bool valid;
    uint32_t bad_total;  // samples taken while invalid or bad
} imu_gyro_check_t;

static inline void imu_gyro_check_reset(imu_gyro_check_t *c) {
    const uint32_t bad = c->bad_total;
    *c = (imu_gyro_check_t){0};
    c->bad_total = bad;
}

static inline bool imu_gyro_saturated(const int16_t g[3]) {
    for (int i = 0; i < 3; ++i) {
        const int v = g[i];
        if (v >= IMU_GYRO_SAT_RAW || v <= -IMU_GYRO_SAT_RAW) {
            return true;
        }
    }
    return false;
}

static inline void imu_gyro_check_feed(imu_gyro_check_t *c, const int16_t a[3], const int16_t g[3]) {
    const bool identical = c->last_g[0] == g[0] && c->last_g[1] == g[1] && c->last_g[2] == g[2];
    if (identical) {
        if (c->same < 0xFFFF) {
            ++c->same;
        }
        if (c->last_a[0] != a[0] || c->last_a[1] != a[1] || c->last_a[2] != a[2]) {
            c->accel_moved = true;
        }
    } else {
        c->same = 0;
        c->accel_moved = false;
    }
    for (int i = 0; i < 3; ++i) {
        c->last_g[i] = g[i];
        c->last_a[i] = a[i];
    }
    const bool bad = imu_gyro_saturated(g) || (c->same >= IMU_GYRO_STUCK_SAMPLES && c->accel_moved);
    if (bad) {
        c->good = 0;
        c->valid = false;
    } else if (c->good < 0xFFFF) {
        ++c->good;
        if (c->good >= IMU_GYRO_RECOVER_SAMPLES) {
            c->valid = true;
        }
    }
    if (!c->valid) {
        ++c->bad_total;
    }
}
