/* SPDX-License-Identifier: MIT */

#include "attitude_logic.h"
#include "turn_logic.h"

#include <stddef.h>

typedef struct {
    attitude_t attitude;
    openmbot_turn_t turn;
} gazebo_turn_t;

size_t gazebo_turn_size(void) {
    return sizeof(gazebo_turn_t);
}

void gazebo_turn_reset(gazebo_turn_t *state) {
    attitude_reset(&state->attitude);
    state->turn.tracking = false;
}

float gazebo_turn_step(gazebo_turn_t *state, const float accel[3], const float gyro[3],
    float wheel_speed, float linear, float requested, float imu_dt, float control_dt, float sample_age) {
    if (imu_dt > 0.0f) {
        const attitude_in_t in = {
            .dt_s = imu_dt,
            .ax_g = accel[0] / ATT_G_MPS2, .ay_g = accel[1] / ATT_G_MPS2, .az_g = accel[2] / ATT_G_MPS2,
            .gx_rps = gyro[0], .gy_rps = gyro[1], .gz_rps = gyro[2],
            .v_mps = wheel_speed, .v_valid = true,
        };
        attitude_step(&state->attitude, &in);
    }
    const float *q = state->attitude.valid ? state->attitude.q : NULL;
    if (linear > -0.08f && linear < 0.08f && requested > -0.15f && requested < 0.15f) {
        q = NULL;
    }
    const float yaw = openmbot_turn_step(&state->turn, requested, control_dt, q, gyro[1], gyro[2], sample_age);
    return openmbot_turn_bound(linear, requested, yaw, 0.056f, 0.069f);
}
