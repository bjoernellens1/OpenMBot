/* SPDX-License-Identifier: MIT */

#include "turn_logic.h"

#include <math.h>

static float clamp(float value, float lo, float hi) {
    return fminf(hi, fmaxf(lo, value));
}

// All rotations here are short: <= 0.30 rad for gyro extrapolation and
// <= 0.20 rad for a command interval. No trigonometry on the control path.
static void rotate(float *x, float *y, float delta) {
    const float d2 = delta * delta;
    const float c = 1.0f - d2 * (0.5f - d2 / 24.0f);
    const float s = delta * (1.0f - d2 * (1.0f / 6.0f));
    const float next_x = c * *x - s * *y;
    *y = s * *x + c * *y;
    *x = next_x;
}

float openmbot_turn_step(openmbot_turn_t *state, float requested_rps, float dt_s,
    const float q[4], float gy, float gz, float pose_age_s) {
    if (!q || !(dt_s > 0.0f && dt_s <= 0.050f)
        || !(pose_age_s >= 0.0f && pose_age_s <= 0.060f) || !isfinite(gy) || !isfinite(gz)) {
        state->tracking = false;
        return requested_rps;
    }

    const float w = q[0], x = q[1], y = q[2], z = q[3];
    float hx = 1.0f - 2.0f * (y * y + z * z);
    float hy = 2.0f * (w * z + x * y);
    const float horizontal_sq = hx * hx + hy * hy;
    const float up_y = 2.0f * (w * x + y * z);
    const float up_z = 1.0f - 2.0f * (x * x + y * y);
    if (!(horizontal_sq >= 0.45f && horizontal_sq <= 1.01f && up_z >= 0.55f)) {
        state->tracking = false;
        return requested_rps;
    }

    // Heading is the world-horizontal projection of the nose. Its derivative
    // uses body Y and Z projected onto world up, even as the chassis banks.
    const float rate = (up_y * gy + up_z * gz) / horizontal_sq;
    const float inv = 1.0f / sqrtf(horizontal_sq);
    hx *= inv;
    hy *= inv;
    rotate(&hx, &hy, clamp(rate * pose_age_s, -0.30f, 0.30f));

    if (!state->tracking) {
        state->x = hx;
        state->y = hy;
        state->tracking = true;
    } else {
        rotate(&state->x, &state->y, requested_rps * dt_s);
    }

    float error = hx * state->y - hy * state->x;
    if (hx * state->x + hy * state->y < 0.877583f) { // heading debt at most 0.5 rad
        error = copysignf(0.479426f, error);
        state->x = 0.877583f * hx - error * hy;
        state->y = 0.877583f * hy + error * hx;
    }
    const float trim = clamp(1.65f * error + 0.52f * (requested_rps - rate), -0.82f, 0.82f);
    return clamp(requested_rps + trim, -4.0f, 4.0f);
}

static float bound_wheel(float requested, float corrected, float stall_min) {
    if (requested >= stall_min) {
        return fmaxf(corrected, stall_min);
    }
    if (requested <= -stall_min) {
        return fminf(corrected, -stall_min);
    }
    return clamp(corrected, fminf(0.0f, requested), fmaxf(0.0f, requested));
}

float openmbot_turn_bound(float linear, float requested, float corrected, float half_track, float stall_min) {
    const float raw = requested * half_track;
    float diff = corrected * half_track;
    diff = bound_wheel(linear + raw, linear + diff, stall_min) - linear;
    diff = linear - bound_wheel(linear - raw, linear - diff, stall_min);
    return diff / half_track;
}
