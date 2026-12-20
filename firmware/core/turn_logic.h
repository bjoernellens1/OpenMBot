/* SPDX-License-Identifier: MIT */
#pragma once

#include <stdbool.h>

typedef struct {
    float x, y;
    bool tracking;
} openmbot_turn_t;

// Right-handed FLU: q rotates body vectors into the local world; gy/gz
// are bias-corrected body rates in rad/s. A null quaternion or stale pose
// releases the heading reference and falls back to the requested rate.
float openmbot_turn_step(openmbot_turn_t *state, float requested_rps, float dt_s,
    const float q[4], float gy, float gz, float pose_age_s);

// Keep each wheel in the same stall-watch direction band as the original
// command, including unmonitored directions close to zero.
float openmbot_turn_bound(float linear, float requested, float corrected, float half_track, float stall_min);
