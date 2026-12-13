/* SPDX-License-Identifier: MIT */
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

enum { EKF_X, EKF_Y, EKF_HEADING, EKF_SPEED, EKF_BIAS, EKF_N };
enum { EKF_WHEELS = 1, EKF_GYRO = 2 };
enum { EKF_NONE, EKF_BASELINE, EKF_GAP, EKF_JOINT, EKF_SPEED_ONLY, EKF_REJECTED };

typedef struct {
    float left_metres_per_degree;
    float right_metres_per_degree;
    float track_m;
    float gyro_scale;
    float initial_bias_rps;
} ekf_calibration_t;

typedef struct {
    uint64_t time_us;
    int32_t left_deg;
    int32_t right_deg;
    int32_t gyro_urad_s;
    uint32_t available;
} ekf_sample_t;

typedef struct {
    float state[EKF_N];
    float covariance[EKF_N][EKF_N];
    uint64_t wheel_age_us;
    uint64_t admitted_wheel_age_us;
    uint64_t gyro_age_us;
    uint32_t wheel_update;
} ekf_output_t;

typedef struct {
    ekf_calibration_t calibration;
    float state[EKF_N];
    float p[EKF_N][EKF_N];
    float transform[EKF_N][EKF_N];
    float scratch[EKF_N][EKF_N];
    uint64_t time_us;
    uint64_t wheel_us;
    uint64_t admitted_us;
    uint64_t gyro_us;
    uint64_t gyro_window_us;
    int32_t left_deg;
    int32_t right_deg;
    float gyro;
    float gyro_integral;
    float wheel_rate;
    bool gyro_available;
} planar_ekf_t;

/* UINT64_MAX marks an unavailable age. A false update ends the replay. */
void planar_ekf_init(planar_ekf_t *ekf, const ekf_calibration_t *calibration);
bool planar_ekf_update(planar_ekf_t *ekf, const ekf_sample_t *sample, ekf_output_t *output);
