/* SPDX-License-Identifier: MIT */
// Handling detection (picked up / carried / put down) and gestures on the device (docs/HANDLING.md). The detector
// (handling_logic.c) runs inside the estimator task on every IMU window; this file is the glue: the reactions
// (frozen odometry, stopped drive, relocalize event), the published state for other tasks and the MicroPython
// bindings. Built with OPENMBOT_IMU.
#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "py/obj.h"

#include "attitude_logic.h"
#include "estimation.h"
#include "handling_logic.h"

typedef struct {
    handling_state_t state;
    bool pose_unreliable;   // kidnapped: odometry held while handled, unreliable until relocalized
    bool on_stand;
    bool gestures, reaction;
    float score, sigma_xy_m, sigma_yaw_rad, tilt_rad;
    uint32_t picks, put_downs, tilt_wakes, shakes, taps, relocalize_seq;
    int64_t since_us, updated_us;
} openmbot_handling_t;

// What the SLAM consumes after a put-down (native_core.handling_relocalize()): the pose held through the handling
// and the displacement uncertainty to widen its search with. seq increments per put-down; 0 = none yet.
typedef struct {
    uint32_t seq;
    int64_t time_us;
    float x_m, y_m, z_m, yaw_rad;      // last known fused 6D pose (held since the pick-up)
    float sigma_xy_m, sigma_yaw_rad;   // 1 sigma displacement / heading uncertainty after the handling
    float handled_s, ref_change_rad;   // time in the hand, change of the ground tilt between pick-up and put-down
} openmbot_relocalize_t;

// Estimator task: one call per IMU window (estimation.c attitude_pass). `pose6` is the 6D position block.
void openmbot_handling_window(const attitude_in_t *in, const attitude_t *att, const openmbot_estimation_t *wheel,
    bool encoders_current, const openmbot_fusion_t *fusion, const attitude_pose_t *pose6, int64_t now_us);
// Estimator task: the odometry integration (wheel, gyro and fused pose) must stay frozen this pair.
bool openmbot_handling_frozen(void);
// Any task.
openmbot_handling_t openmbot_handling_read(void);
openmbot_relocalize_t openmbot_handling_relocalize_read(void);
// motion.c: a drive must not run (PICKED_UP, CARRIED or the PUT_DOWN hold) and reaction is enabled.
bool openmbot_handling_reaction(void);
// power.c: handling activity within the last 2 s, or a tilt-to-wake: counts as wake-on-motion for the power policy.
bool openmbot_handling_activity(int64_t now_us);

extern const mp_obj_fun_builtin_fixed_t openmbot_handling_config_obj;
extern const mp_obj_fun_builtin_fixed_t openmbot_handling_relocalize_obj;
extern const mp_obj_fun_builtin_fixed_t openmbot_handling_relocalized_obj;
extern const mp_obj_fun_builtin_fixed_t openmbot_gesture_events_obj;
// health()['handling']
mp_obj_t openmbot_handling_health(void);
