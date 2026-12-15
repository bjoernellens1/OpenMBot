/* SPDX-License-Identifier: MIT */
// Glue of the stuck / lifted detector (stuck_logic.c) to the estimator task and the motion authority.
// docs/STUCK.md. Compiled with OPENMBOT_ESTIMATION and OPENMBOT_IMU.
#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "stuck_logic.h"

typedef struct {
    stuck_state_t state;
    uint8_t evidence;       // STUCK_EV_* bits
    float conf, lift_conf;
    int64_t since_us;       // esp_timer time the current state began
    int64_t updated_us;     // esp_timer time of the last detector step (0 = never)
    uint32_t transitions;
} openmbot_stuck_t;

// Estimator task only, once per encoder pair. Returns true when the fused pose must hold (STUCK or LIFTED).
bool openmbot_stuck_pair(int32_t left_deg, int32_t right_deg, float dt_s, bool gyro_ok, float gyro_rps, bool slip,
    bool accel_ok, float ax_g, float ay_g, float az_g, int64_t now_us);
// Snapshot, any task. A state older than 0.5 s is reported as STUCK_OK (the estimator stopped feeding).
openmbot_stuck_t openmbot_stuck_read(void);
// Reaction policy (default: stop the wheels after 1.0 s of STUCK, LIFTED at once).
void openmbot_stuck_policy_set(uint32_t grace_ms, bool enabled);
stuck_policy_t openmbot_stuck_policy(void);
// Decision of the motion authority: 0 none, 1 stop (MOTION_STUCK), 2 stop (MOTION_LIFTED).
int openmbot_stuck_reaction(int64_t now_us);
