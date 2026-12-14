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

void openmbot_estimation_start(void);
// Short critical section copying a few words; no allocation, safe from any task.
openmbot_estimation_t openmbot_estimation_read(void);

extern const mp_obj_fun_builtin_fixed_t openmbot_estimation_odometry_obj;
extern const mp_obj_fun_builtin_fixed_t openmbot_estimation_history_obj;
