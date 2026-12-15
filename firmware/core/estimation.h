/* SPDX-License-Identifier: MIT */

#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "py/obj.h"

// Wheel-only planar odometry for the physical build (OPENMBOT_ESTIMATION).
// Local frame: x forward, y left, yaw counter-clockwise, origin at the first encoder pair.
typedef struct {
    bool valid;         // at least one integrated pair
    bool rate_valid;    // v and w come from two consecutive pairs without a gap
    float x_m, y_m, yaw_rad;
    float v_mps, w_rps;
    int64_t time_us;           // receipt time of the newer sample of the last pair
    int64_t oldest_receipt_us; // receipt time of the older sample of the last pair
    uint32_t pairs;
} openmbot_estimation_t;

// Gyro-only and fused estimates (same local frame, same wheel distance, yaw from the IMU gyro).
// gyro-only: wheel linear speed + gyro yaw ("gyro odometry"). fused: yaw rate is a complementary
// blend of the bias-corrected gyro and the wheel-derived rate (gyro-dominant; gyro-only while the
// wheels slip). v is shared with the wheel-only estimate (same ds / dt).
// Single sign constant: chip +Z rotation == counter-clockwise when the board lies flat with
// accel Z = +1 g (standard MPU right-handed axes; ASSUMED, not verified by a rotation test).
#define GYRO_Z_SIGN 1.0f

typedef struct {
    bool gyro_valid;    // the gyro has contributed at least once (latched; health uses gyro_valid && gyro_fresh)
    bool gyro_fresh;    // the last pair had gyro data (otherwise yaw advanced from the wheels)
    bool bias_valid;    // bias was measured at rest (otherwise a prior)
    bool stationary;    // wheels still, accel at 1 g and steady, gyro quiet for the window
    bool slip;          // wheel and gyro yaw rates disagree strongly
    float bias_rps;
    float gx_m, gy_m, gyaw_rad, gw_rps;
    float fx_m, fy_m, fyaw_rad, fw_rps;
    float accel_g;      // mean |accel| of the last pair, in g
    // Internal rest-window state.
    float still_s, still_rate_s, rest_min_g, rest_max_g;
    uint8_t slip_pairs;
    bool hold;          // gyro lost (off/stuck/saturated): yaw follows the wheels until the bias is re-measured
} openmbot_fusion_t;

// Fixed-point mirror of the latest pair for the RAM history (history.c), converted once per pair
// in the estimator task so the history writer never touches a float. Fields, in order: wheel
// x y (mm), wheel yaw (0.1 mrad), v (mm/s), w (mrad/s), fused x y (mm), fused yaw (0.1 mrad),
// fused w (mrad/s), flags (history_t flags: bit0 rate valid, 1 gyro fresh, 2 bias, 3 slip, 4 still).
typedef struct {
    bool valid;
    uint32_t pairs;
    int32_t field[10];
} openmbot_pose_fixed_t;

// Gyro-aided roll/pitch of the fused estimate (attitude_logic.h): published with the same estimator
// task, in body FLU axes. valid = the filter runs on a healthy gyro; the raw
// accelerometer-only tilt of the same window and the accelerometer weight (0 = gyro only) are
// diagnostics.
typedef struct {
    bool valid;
    float roll_rad, pitch_rad, raw_roll_rad, raw_pitch_rad, weight;
    int64_t time_us;  // esp_timer time of the IMU window end
    float up_x;               // world-vertical component of the body x-axis (attitude_logic.h)
    float roll_rate_rps, pitch_rate_rps;  // bias-corrected body rates in the published angle convention
    float q[4];               // body FLU to local FLU, (w, x, y, z)
    // Position block below is written by the pair step, everything above by the IMU pass.
    // 6D fused position (attitude_logic.h attitude_pose_t): x y horizontal (planar-compatible), z up.
    float x_m, y_m, z_m, path_m;  // keep contiguous and last: copied as one block
} openmbot_attitude_t;
openmbot_attitude_t openmbot_attitude_read(void);
// Wheel, fusion and 6D snapshot under one lock (the 20 Hz ODOMETRY stream).
void openmbot_estimation_pose_read(openmbot_estimation_t *state, openmbot_fusion_t *fusion, openmbot_attitude_t *att);

void openmbot_estimation_start(void);
// Wake the estimator after an encoder completion; safe before the task exists, no allocation.
void openmbot_estimation_notify(void);
// Latency counters since boot (32-bit): wakeups, now - oldest encoder receipt at publish
// (max, mean), now - IMU sample time at the pair read (max).
typedef struct {
    uint32_t wakeups, pair_age_max_us, pair_age_mean_us, imu_age_max_us;
} openmbot_estimation_stats_t;
openmbot_estimation_stats_t openmbot_estimation_stats(void);
openmbot_pose_fixed_t openmbot_estimation_pose_fixed(void);
openmbot_fusion_t openmbot_fusion_read(void);
// Wheel and fusion snapshots copied together under one lock: the two can never mix generations.
void openmbot_estimation_fusion_read(openmbot_estimation_t *state, openmbot_fusion_t *fusion);
// Short critical section copying a few words; no allocation, safe from any task.
openmbot_estimation_t openmbot_estimation_read(void);

extern const mp_obj_fun_builtin_fixed_t openmbot_estimation_odometry_obj;
extern const mp_obj_fun_builtin_fixed_t openmbot_estimation_history_obj;
