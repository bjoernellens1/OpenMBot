/* SPDX-License-Identifier: MIT */
// Shield liveness classifier and recovery driver (docs/POWER.md "Shield recovery"). The pure logic is
// hw_logic.h; this file gathers its inputs from the driver registry and runs in the acquisition task.
#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "hw_logic.h"

typedef struct {
    shield_state_t state;
    bool needs_power_cycle;   // gave up: unplug USB, chassis off 10 s, on
    uint8_t attempts;         // enumeration attempts since the state went bad
    uint32_t since_ms;
    uint32_t recoveries;
    uint32_t reply_age_ms;    // UINT32_MAX = never
    uint32_t battery_constant_ms;
    int32_t chassis_mv;       // sense reading, -1 unknown (published even while the classifier does not use it)
    bool chassis_used;
    bool modules_ever_seen;   // an mBuild module answered enumeration since boot
    uint8_t modules_now;      // modules of the latest enumeration
} shield_status_t;

// Acquisition task, every loop pass (rate-limited inside): classify and drive the recovery. The caller
// performs the returned action (re-enumerate from scratch, or re-engage the motors).
shield_action_t openmbot_shield_step(int64_t now_us);
// An enumeration finished with `modules` modules found.
void openmbot_shield_note_enumeration(uint8_t modules);
shield_status_t openmbot_shield_status(void);
