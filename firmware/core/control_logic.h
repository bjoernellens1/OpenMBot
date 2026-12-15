/* SPDX-License-Identifier: MIT */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "motion_profile.h"

/* Wheel and body motion control of the physical motion authority (docs/CONTROL.md).
 *
 * Pure float C, header + one source file, no allocation, no globals, bounded loops: compiled on the host
 * by tests/test_control_*.py against the simulator's motor model and by motion.c on the device. The
 * authority (lease, stall, expiry, STOP) stays in motion.c; this module only turns the requested body
 * speed (v, w) into the wheel rpm sent to the shield, once per control tick (10 ms), and never produces a
 * request when motion.c does not hold a live lease (`active` false resets everything).
 *
 * Conventions: v in m/s forward, w in rad/s counter-clockwise, yaw counter-clockwise, pitch nose-up and
 * roll right-side-down positive (ATTITUDE of the 6D estimator), wheel angle in body-forward degrees. */

// ctl_params_t.mode bits.
enum {
    CTL_MODE_PROFILE = 1,  // jerk/acceleration-limited profile on v and w
    CTL_MODE_FF = 2,       // calibrated feedforward (per-wheel gain, radius, track, deadband); off = legacy nominal conversion
    CTL_MODE_YAW = 4,      // yaw-rate and heading loop on the fused gyro yaw
    CTL_MODE_SPEED = 8,    // linear-speed loop on the wheel least-squares speed
    CTL_MODE_SLOPE = 16,   // gravity feedforward from pitch
    CTL_MODE_TIP = 32,     // acceleration / yaw-rate limits that tighten with pitch and roll
};

#define CTL_V_MAX 0.85f        // motion.c MAX_LINEAR_MM_S
#define CTL_W_MAX 4.0f         // motion.c MAX_ANGULAR_MRAD_S
#define CTL_RPM_MAX 250.0f     // motion.c MAX_WHEEL_RPM
// Legacy nominal conversion (firmware/core/motion.c before this module); used while CTL_MODE_FF is off.
#define CTL_NOMINAL_RADIUS_M 0.0325f
#define CTL_NOMINAL_HALF_TRACK_M 0.056f
#define CTL_FIT_MAX 12

// All fields are floats so the parameter table (control_params.c) can address them by offset.
typedef struct {
    float mode;
    // Wheel calibration (feedforward).
    float gain_l, gain_r;       // shield scale: measured / commanded wheel rotation speed, steady state
    float radius_m;             // effective wheel radius (tape calibration)
    float half_track_m;         // effective half track (gyro calibration)
    float rpm_min;              // smallest commanded |rpm| that moves the wheel (deadband), 0 = none
    float lag_s;                // wheel speed time constant: the profile acceleration is fed forward by lag_s * a (lag lead)
    // Profile.
    float a_lin, a_lin_dec, j_lin;   // m/s^2, m/s^2 (toward zero), m/s^3
    float a_ang, a_ang_dec, j_ang;   // rad/s^2, rad/s^2, rad/s^3
    // Yaw loop.
    float kp_w, ki_w, kh;       // rate P (-), rate I (1/s), heading P (1/s)
    float w_corr_max;           // rad/s, bound of the whole correction
    float h_err_max;            // rad, heading reference never leads the measured yaw by more
    // Speed loop.
    float kp_v, ki_v, v_corr_max;
    float fit_n;                // encoder samples of the speed fit
    // Slope and tip protection.
    float slope_k;              // m/s of extra commanded speed per unit sin(pitch)
    float tip_pitch_soft, tip_pitch_hard;  // rad: limits start tightening / reach tip_min_scale
    float tip_roll_soft, tip_roll_hard;
    float tip_min_scale;        // 0.1..1
} ctl_params_t;

typedef struct {
    int64_t t_us[CTL_FIT_MAX];
    int32_t deg[CTL_FIT_MAX];
    uint8_t count, head;
} ctl_wheel_est_t;

typedef struct {
    ctl_wheel_est_t wheel[2];
    mprof_t pv, pw;
    float yaw_ref;
    bool yaw_ref_valid;
    float iw, iv;
    float w_corr, v_corr;       // slewed corrections actually applied
    // Latest diagnostics.
    float v_left, v_right;      // wheel speeds, m/s (least-squares fit, calibrated radius)
    bool speed_valid;
    float v_wheel, w_wheel;
    float tip_scale, slope_ff;
} ctl_t;

typedef struct {
    bool active;                // motion.c holds a live lease; false resets the controller and outputs zero
    float v_target, w_target;   // requested body speed
    bool w_valid;               // gyro yaw rate and yaw trustworthy (fusion fresh, no hold)
    float w_meas, yaw_meas;     // rad/s, rad (fused, counter-clockwise)
    bool v_valid;
    float v_meas;               // m/s measured linear speed (wheel fit or fused velocity)
    bool att_valid;
    float pitch_rad, roll_rad;
    bool inhibit;               // stuck / slip flag: feedback loops fade out (hook of feat/stuck-detect)
} ctl_input_t;

typedef struct {
    float left_rpm, right_rpm;  // shield wheel speed commands
    float v_out, w_out;         // body speed behind the mix
    float v_prof, w_prof;
    bool limited;               // the rpm clamp scaled the request
} ctl_output_t;

void ctl_params_default(ctl_params_t *p);
// Range check of every field (finite, inside the table bounds of control_params.c is checked there).
bool ctl_params_sane(const ctl_params_t *p);
void ctl_reset(ctl_t *c);
// Feed the newest encoder sample of one wheel (0 left, 1 right); device acquisition time, wire degrees
// (modulo 2^32). Returns false for a duplicate or older sample.
bool ctl_wheel_push(ctl_t *c, unsigned wheel, int64_t t_us, int32_t deg);
// Least-squares slope over the newest `n` samples in deg/s; false when fewer than 2 samples or a zero span.
bool ctl_wheel_slope(const ctl_wheel_est_t *e, unsigned n, float *deg_per_s);
// Recompute the wheel speeds, v_wheel and w_wheel after pushing samples.
void ctl_update_speeds(ctl_t *c, const ctl_params_t *p);
void ctl_step(ctl_t *c, const ctl_params_t *p, const ctl_input_t *in, float dt, ctl_output_t *out);
