/* SPDX-License-Identifier: MIT */
#pragma once

#include <stdbool.h>
#include <stdint.h>

// Gyro-aided roll/pitch (gravity direction) of the fused estimate (docs/DRIVERS.md "Attitude").
// Pure float32 logic, no allocation, no ESP-IDF: estimation.c feeds it one IMU window per step and
// tests/test_attitude.py compiles it on the host.
//
// Frame: IMU chip axes == robot FLU (x forward, y left, z up; accel Z = +1 g flat), the same
// assumption as SCALED_IMU in native_mavlink.c. The filter propagates a unit quaternion and derives "up" in the body
// frame (what a resting accelerometer reads). The filtered angles use rotation about the FLU body axes:
// roll = atan2(gy, gz), pitch = atan2(-gx, hypot(gy, gz)) (negative when nose-up).
// The accelerometer measures specific force f = up + a_lin, so a_lin (forward dv/dt,
// centripetal v*w to the left for counter-clockwise w) is removed before the gravity correction.

#define ATT_G_MPS2 9.80665f

typedef struct {
    // Inputs of one window (means over dt_s of IMU samples). Gyro in rad/s, FLU; gz is the
    // bias-corrected counter-clockwise rate, gx/gy are raw (the filter keeps their bias).
    float dt_s;
    float ax_g, ay_g, az_g;
    float gx_rps, gy_rps, gz_rps;
    float v_mps;        // wheel speed (forward positive); ignored unless v_valid
    bool v_valid;       // wheel rate is fresh
    bool still;         // wheels still, accel at 1 g and gyro quiet (estimator's rest decision)
} attitude_in_t;

typedef struct {
    bool valid;                 // state initialised from an accelerometer window
    float gx, gy, gz;           // unit "up" vector in the body frame
    float bx, by;               // gyro x/y bias estimate, rad/s
    float roll_rad, pitch_rad;  // rotation about the body FLU x and y axes
    float raw_roll_rad, raw_pitch_rad;  // accelerometer-only tilt of the same window (debug)
    float weight;               // accelerometer weight 0..1 of the last step (0 = gyro only)
    // Internals.
    float v_f, dvdt, lp_x, lp_y, lp_z, hf2, prev_x, prev_y, prev_z, jolt_s, age_s, starve_s;
    float q[4];  // body FLU to local FLU, (w, x, y, z)
} attitude_t;

void attitude_reset(attitude_t *a);
// One window. dt_s outside (0, ATT_MAX_DT_S] re-initialises from the accelerometer.
void attitude_step(attitude_t *a, const attitude_in_t *in);
// Weakly align to fused planar heading while upright. Call only with a fresh heading.
void attitude_align_heading(attitude_t *a, float heading, float dt);
// Quaternion (w, x, y, z) of the FRD body in the local FRD frame from FRD roll, pitch, yaw
// (ZYX order), as MAVLink ODOMETRY carries it.
void attitude_quaternion(float roll, float pitch, float yaw_frd, float q[4]);

// 6D position of the fused estimate: wheel travel along the 3D body x-axis. With "up" = (gx, gy, gz)
// in the body frame the world-vertical component of the body x-axis is gx, so a step ds climbs
// ds * gx and its horizontal part is shortened by sqrt(1 - gx^2). The planar fused x/y of
// estimation.c stay untouched (backward compatible); the 6D position is fused x/y plus the
// accumulated horizontal shortening (corr_*), which is exactly zero on a level floor. z is up
// (the MAVLink message flips it to FRD).
typedef struct {
    float corr_x_m, corr_y_m, z_m;
    float path_m;       // distance travelled (covariance model)
} attitude_pose_t;

// One pair: ds = wheel travel, (dx, dy) = horizontal planar fused displacement of the same pair,
// up_x = attitude_t.gx (0 when the attitude is not valid: planar).
void attitude_pose_advance(attitude_pose_t *p, float ds, float dx, float dy, float up_x);
