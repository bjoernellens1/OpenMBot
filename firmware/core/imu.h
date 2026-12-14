/* SPDX-License-Identifier: MIT */
#ifndef OPENMBOT_IMU_H
#define OPENMBOT_IMU_H

#include <stdbool.h>
#include <stdint.h>

typedef struct {
    float acceleration[3];
    float gyro[3];
    int64_t receipt_us;
    uint32_t sequence;
    bool valid;
} imu_sample_t;

typedef enum {
    IMU_UNAVAILABLE = 0,
    IMU_FRESH = 1,
    IMU_STALE = 2,
} imu_status_t;

void openmbot_imu_start(void);
imu_status_t openmbot_imu_snapshot(imu_sample_t *sample);

#endif
