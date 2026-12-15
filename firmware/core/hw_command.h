/* SPDX-License-Identifier: MIT */
// MAVLink commands of the hardware layer (docs/MAVLINK.md, docs/POWER.md). Parameter validation lives here
// and is host-tested; native_mavlink_cmd.c only authenticates, calls openmbot_hw_command() and acknowledges.
#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "hw_logic.h"

// MAV_CMD_USER_2: param1 = peripheral id (periph_id_t), param2 = mode (0 auto, 1 on, 2 off), param3 = value (CPU
// ceiling in MHz for `cpu`; for `color`: 0 leaves the LED brightness alone, 1..101 sets it to 0..100 %), param4 = 1 confirms an estimator pause (needed for imu off). Signed commands only.
// The full reset is MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN with param1 = 3 (param1 = 1 stays the plain reboot).
#define OPENMBOT_CMD_PERIPHERAL 31011
#define OPENMBOT_REBOOT_FULL 3
// MAV_CMD_USER_3: rerun the power-on self-test (docs/SELFTEST.md). param1 = 0 checks only, 1 includes the motor
// twitch; params 2..4 must be 0. Signed, and refused (HWCMD_BUSY) while a motion owner holds the authority.
#define OPENMBOT_CMD_SELFTEST 31012

typedef enum {
    HWCMD_OK = 0,
    HWCMD_BAD_PARAMS = 1,   // unknown id, mode or value
    HWCMD_REFUSED = 2,      // wifi off over the air, imu off without the pause confirmation
    HWCMD_BUSY = 3,         // reset: armed, driving or already running
} hwcmd_result_t;

bool openmbot_hw_command_known(uint16_t command);
// Peripheral command; the reset command goes through openmbot_hw_reset_request directly.
hwcmd_result_t openmbot_hw_command(uint16_t command, float param1, float param2, float param3, float param4);
// Provided by hw_reset.c / peripherals.c (stubs in the host harness). Results: 0 ok, -1 bad id, -2 bad value, -3 needs force.
int openmbot_hw_peripheral_set(int id, int mode, uint32_t value, bool force);
bool openmbot_hw_reset_request_level(int level);
// Provided by selftest.c (stub in the host harness): false while motion is held or a run is pending.
bool openmbot_selftest_request(bool motors);
