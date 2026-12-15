/* SPDX-License-Identifier: MIT */

#pragma once

#include <stdbool.h>
#include <stdint.h>

typedef enum {
    MOTION_LINK = 1,
    MOTION_PYTHON,
    MOTION_LINK_TCP,
    MOTION_GAMEPAD,
    MOTION_MAVLINK,  // MAVLink 2 stage M3 (docs/MAVLINK.md)
    MOTION_SELFTEST, // power-on self-test motor twitch (docs/SELFTEST.md, SECURITY.md)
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
    MOTION_LINK_LOST,
    MOTION_CHASSIS_OFF,       // the chassis power switch is off (power-state model): refuses arming, stops a drive
    MOTION_BATTERY_CRITICAL,  // battery critical and no external supply: refuses arming
    MOTION_STUCK,             // 12: wheels turn but the robot does not move for the grace period (docs/STUCK.md)
    MOTION_LIFTED,            // 13: wheels turn in the air (picked up, on a stand): stops at once
    MOTION_EDGE = 14,         // 14: edge guard (edge.c, docs/EDGE.md): a drop ahead, a nose dip or free fall
} motion_stop_t;

typedef struct {
    motion_owner_t owner;  // 0 while nobody holds the lease
    bool driving;          // a drive setpoint is published
    bool maintenance;
    motion_stop_t stop;    // reason of the latest disarm; MOTION_IDLE after a drive request
} openmbot_motion_status_t;

void openmbot_motion_start(void);
// Read-only snapshot taken under the motion lock.
openmbot_motion_status_t openmbot_motion_status(void);
bool openmbot_motion_arm(motion_owner_t owner);
// Why an arm would be refused by the power-state model: MOTION_CHASSIS_OFF, MOTION_BATTERY_CRITICAL or MOTION_IDLE (none).
// A refused arm also leaves that code in openmbot_motion_status().stop.
motion_stop_t openmbot_motion_arm_block(void);
bool openmbot_motion_drive(motion_owner_t owner, int32_t linear_mm_s,
                           int32_t angular_mrad_s, uint32_t lifetime_ms);
void openmbot_motion_disarm(motion_stop_t reason);
// Disarms only while `owner` holds the lease; returns whether it did.
bool openmbot_motion_disarm_owner(motion_owner_t owner, motion_stop_t reason);
void openmbot_motion_set_maintenance(bool blocked);
// Reserve maintenance only when no owner is armed and no other maintenance holds it.
bool openmbot_motion_try_maintenance(void);
// Disarms of an armed owner per motion_stop_t reason since boot.
void openmbot_motion_stop_counts(uint32_t out[16]);

#if OPENMBOT_MOTION
// UART2 owner only. Returns true with wheel rpm for a fresh lease; *stop reports and clears a
// pending stop. A pending stop suppresses the drive request.
bool openmbot_motion_wheel_request(float *left_rpm, float *right_rpm, bool *stop, int64_t now_us);
#endif
