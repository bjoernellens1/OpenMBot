/* SPDX-License-Identifier: MIT */
#pragma once

#include <stdbool.h>

/* Jerk- and acceleration-limited 1-D speed profile (docs/CONTROL.md). Pure float C: no allocation, no
 * globals, no ESP dependency; compiled on the host by tests/test_control_profile.py.
 *
 * Each step slews the acceleration a toward a_des = s * min(a_lim, sqrt(2 * c * jerk * remaining)),
 * s = sign(target - v), at most jerk * dt per step. The square-root term is the largest acceleration from
 * which the jerk limit can still bring a to zero exactly when v reaches the target (remaining = the distance left after this step, c = 0.6 keeps margin for
 * the discrete step), so a step from rest or from constant speed never overshoots. A target moved against a
 * running acceleration can overshoot by at most a^2 / (2 * jerk): the jerk limit is never violated. */
typedef struct {
    float v;  // profile speed
    float a;  // profile acceleration
} mprof_t;

typedef struct {
    float a_acc;  // acceleration limit while |v| grows
    float a_dec;  // deceleration limit toward zero or against the motion (the "stop profile")
    float jerk;   // jerk limit, > 0
} mprof_limits_t;

void mprof_reset(mprof_t *p);
// Advance by dt seconds toward `target`; returns the new profile speed. dt <= 0.1 s.
float mprof_step(mprof_t *p, float target, const mprof_limits_t *limits, float dt);
