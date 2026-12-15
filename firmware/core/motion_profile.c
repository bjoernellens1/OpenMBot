/* SPDX-License-Identifier: MIT */

#include <math.h>

#include "motion_profile.h"

#define MARGIN 0.6f   // fraction of the sqrt braking envelope used (discrete-time margin)
#define SNAP_V 1e-4f  // |target - v| and |a| below this settle exactly
#define SNAP_A 1e-3f

void mprof_reset(mprof_t *p) {
    p->v = 0.0f;
    p->a = 0.0f;
}

float mprof_step(mprof_t *p, float target, const mprof_limits_t *limits, float dt) {
    if (!(dt > 0.0f) || !(limits->jerk > 0.0f) || !isfinite(target)) {
        return p->v;
    }
    const float err = target - p->v;
    const float s = (err > 0.0f) - (err < 0.0f);
    // Speeding up: same direction as the motion (or from rest). Everything else is a deceleration.
    const bool decel = s != 0.0f && p->v != 0.0f && s != (float)((p->v > 0.0f) - (p->v < 0.0f));
    const float a_lim = decel ? limits->a_dec : limits->a_acc;
    // A deceleration also ends in a jerk-limited ramp; scale its jerk with the larger limit.
    const float jerk = decel && limits->a_acc > 0.0f ? limits->jerk * fmaxf(1.0f, limits->a_dec / limits->a_acc)
                                                     : limits->jerk;
    // Look one step ahead: the speed the current acceleration reaches by the end of this step.
    const float remaining = fmaxf(0.0f, (target - (p->v + p->a * dt)) * s);
    const float envelope = sqrtf(2.0f * MARGIN * jerk * remaining);
    const float a_des = s * fminf(a_lim, envelope);
    const float step = jerk * dt;
    const float a_before = p->a;
    if (a_des > p->a + step) {
        p->a += step;
    } else if (a_des < p->a - step) {
        p->a -= step;
    } else {
        p->a = a_des;
    }
    // Trapezoidal integration of v.
    p->v += 0.5f * (a_before + p->a) * dt;
    if ((p->v - target) * s > 0.0f) {  // crossed the target within the step: settle on it
        p->v = target;
        p->a = 0.0f;
    } else if (fabsf(target - p->v) < SNAP_V && fabsf(p->a) < SNAP_A) {
        p->v = target;
        p->a = 0.0f;
    }
    return p->v;
}
