/* SPDX-License-Identifier: MIT */

#pragma once

#include <stdbool.h>
#include <stdint.h>

typedef enum {
    MOTION_LINK = 1,
    MOTION_PYTHON,
} motion_owner_t;

typedef enum {
    MOTION_IDLE,
    MOTION_REQUESTED_STOP,
    MOTION_EXPIRED,
    MOTION_ENCODER_STALE,
    MOTION_WHEEL_STALLED,
    MOTION_SESSION_CHANGED,
    MOTION_VM_RESET,
    MOTION_MAINTENANCE,
    MOTION_WATCHDOG_FAILURE,
} motion_stop_t;

void openmbot_motion_start(void);
bool openmbot_motion_arm(motion_owner_t owner);
bool openmbot_motion_drive(motion_owner_t owner, int32_t linear_mm_s,
                           int32_t angular_mrad_s, uint32_t lifetime_ms);
void openmbot_motion_disarm(motion_stop_t reason);
void openmbot_motion_set_maintenance(bool blocked);
#if OPENMBOT_SIM_STANDBY
bool openmbot_motion_is_disarmed(void);
#endif
