/* SPDX-License-Identifier: MIT */
// Full system reset (docs/POWER.md "Full reset"): the ordered peripheral reset sequence of hw_logic.h
// executed by a dedicated task, with the per-step result kept in RTC memory across the restart.
#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "hw_logic.h"

enum { HW_SOURCE_PYTHON = 0, HW_SOURCE_MAVLINK = 1, HW_SOURCE_LINK = 2 };

// Creates the reset task and reads the RTC record of the previous reset; call once from app_main, before
// the power manager starts (it asks openmbot_hw_reset_woke()).
void openmbot_hw_start(void);
// Starts a reset of `level` 200 ms from now (time for a COMMAND_ACK). False when motion is armed or
// driving, a reset already runs, or the level is unknown. Returns immediately.
bool openmbot_hw_reset_request(hw_reset_level_t level, uint8_t source);
bool openmbot_hw_reset_running(void);
// The record of the reset that ended the previous boot (valid = a reset ran since power-on).
bool openmbot_hw_last_reset(hw_reset_record_t *out);
// Resets requested since power-on (RTC counter), and whether this boot is the wake of a FULL reset
// (the power manager must not treat that timer wake as a host check-in).
uint32_t openmbot_hw_reset_count(void);
bool openmbot_hw_reset_woke(void);

// UART2 jobs: only the acquisition task may touch UART2, so the reset task posts them there
// (native_core.c) and waits. Returns true when the job completed in time.
enum { HW_UART_JOB_MOTORS_STOP = 1, HW_UART_JOB_MBUILD = 2, HW_UART_JOB_MOTORS_ENGAGE = 3 };
bool openmbot_hw_uart_job(int job, uint32_t timeout_ms);
// Runs one reset step by itself (never the restart step), only while disarmed. True when the step succeeded.
bool openmbot_hw_run_step(hw_step_t step);

// First call of app_main: applies the boot options (UART2 TX pin hold release / early idle) and registers the
// pre-restart hold. hold / early / idle_ms < 0 keep the setting; out = {hold, early, idle_ms}.
void openmbot_hw_early_init(void);
void openmbot_hw_boot_options(int hold, int early, int idle_ms, int *out);
// Recovery experiment variant for HW_UART_JOB_RECOVER (set before posting the job).
extern volatile int openmbot_hw_recover_variant;
enum { HW_UART_JOB_RECOVER = 4 };
