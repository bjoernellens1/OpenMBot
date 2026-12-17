/* SPDX-License-Identifier: MIT */

#pragma once

#include <stdint.h>

#include "py/obj.h"

#include "core_state.h"

// RAM-only delta-compressed history (docs/HISTORY.md). Built with recording.c.
void openmbot_history_start(void);
// One call per 20 ms recorder slot with the battery, left, right, sonar snapshot.
void openmbot_history_tick(uint64_t slot, int64_t tick_us, const core_sample_t samples[MBUILD_SENSOR_COUNT]);
// Wheel setpoint last sent to the motor shield, in 0.1 rpm (acquisition task).
void openmbot_history_note_wheels(int32_t left_dec_rpm, int32_t right_dec_rpm);

extern const mp_obj_fun_builtin_var_t openmbot_history_blocks_obj;
extern const mp_obj_fun_builtin_fixed_t openmbot_history_status_obj;
