/* SPDX-License-Identifier: MIT */
// MAVLink 2 stage M3: managed motion commands, acknowledgements and message signing.
// Message table, frames, lease, signing and refusal codes: docs/MAVLINK.md. This module only
// validates and calls motion.c; it holds no motion authority of its own.

#pragma once

#include <stdbool.h>
#include <stdint.h>

#ifndef MAVLINK_COMM_NUM_BUFFERS
#define MAVLINK_COMM_NUM_BUFFERS 1
#endif
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Waddress-of-packed-member"
#include "third_party/mavlink/common/mavlink.h"
#pragma GCC diagnostic pop

// Refusal and result codes. They travel in COMMAND_ACK.result_param2, in the "om_lastref"
// NAMED_VALUE_INT and in the rate-limited STATUSTEXT "M3 refuse: <name>".
typedef enum {
    MAVCMD_OK = 0,
    MAVCMD_UNSIGNED = 1,        // a command that needs a valid signature arrived unsigned or badly signed
    MAVCMD_BAD_PARAMS = 2,
    MAVCMD_BUSY = 3,            // another owner (Link, gamepad, Python) holds motion
    MAVCMD_MAINTENANCE = 4,
    MAVCMD_NOT_READY = 5,       // motion watchdog or debug gate refuses to arm
    MAVCMD_NOT_ARMED = 6,       // setpoint without an arm from this MAVLink source
    MAVCMD_BAD_FRAME = 7,
    MAVCMD_BAD_MASK = 8,
    MAVCMD_OUT_OF_RANGE = 9,    // NaN or beyond the motion limits
    MAVCMD_NOT_OWNER = 10,      // signed setpoint from a different system/component than the one that armed
    MAVCMD_NO_KEY = 11,         // signing key was not provisioned: commands disabled
    MAVCMD_MOTION_REFUSED = 12, // motion.c refused the drive (stale encoders, expired lease)
    MAVCMD_ARMED = 13,          // reboot refused while armed or driving
    MAVCMD_UNSUPPORTED = 14,
    MAVCMD_CHASSIS_OFF = 15,    // arm refused: the chassis power switch is off (power-state model)
    MAVCMD_BATTERY_CRITICAL = 16, // arm refused: battery critical
    MAVCMD_REASON_COUNT
} mavcmd_reason_t;
// OPENMBOT_SLAM builds (docs/SLAM.md "Firmware test release") also use result_param2 17 (SLAM not enabled), 19 (map generation mismatch) and
// 20 (duplicate, with result ACCEPTED) for the signed SLAM control command; they never reach reason_names[].
#define OPENMBOT_CMD_SLAM_CONTROL 42120  // COMMAND_LONG: param1 action 1..5, param2 expected map generation

enum {
    MAVCMD_LEASE_MS = 300,          // fixed lease, renewed by every accepted setpoint (<= motion MAX_LEASE_MS)
    MAVCMD_SILENCE_US = 250000,     // no authenticated message from the owner: disarm (as Link TCP)
    MAVCMD_REBOOT_DELAY_MS = 200,
    // SET_POSITION_TARGET_LOCAL_NED type_mask: only vx (bit 3) and yaw_rate (bit 11) are used.
    MAVCMD_TYPE_MASK = 0x5F7,       // bits 0,1,2,4,5,6,7,8,10 ignored; bit 9 (force) is don't-care
    MAVCMD_TYPE_MASK_DONT_CARE = 0x200,
};

typedef struct {
    uint32_t refused;       // refused commands and setpoints
    uint32_t accepted;      // accepted arm / setpoint / reboot commands
    uint32_t bad_signature; // signed packets that failed verification (bad tag, replay, old, ...)
    uint32_t silence_stops; // owner went silent and was disarmed
    uint8_t last_reason;    // mavcmd_reason_t of the latest refusal
    bool signing;           // a key is provisioned
} openmbot_mavlink_cmd_health_t;

// `send` transmits one finalized message to the current peer (native_mavlink.c). `psk` is the 32-byte
// Link key (NULL leaves commands disabled; stop stays accepted). Safe to call again with a key.
typedef void (*openmbot_mavlink_cmd_send_t)(const mavlink_message_t *message);
void openmbot_mavlink_cmd_init(openmbot_mavlink_cmd_send_t send, const uint8_t psk[32]);
// SHA-256("openmbot-mavlink-sign" || psk), exposed for the host tests.
void openmbot_mavlink_cmd_derive_key(const uint8_t psk[32], uint8_t key[32]);
// Points a translation unit's channel status at the shared signing state (the generated library keeps
// one static status per translation unit).
void openmbot_mavlink_cmd_attach(mavlink_status_t *status);
// One parsed message; `now_us` is the receipt time. The signing verdict is read from the shared state.
void openmbot_mavlink_cmd_handle(const mavlink_message_t *message, int64_t now_us);
// Every task tick: silence watchdog and stop notifications.
void openmbot_mavlink_cmd_poll(int64_t now_us);
// 1 Hz: arm/refusal counters as NAMED_VALUE_INT.
void openmbot_mavlink_cmd_telemetry(int64_t now_us);
openmbot_mavlink_cmd_health_t openmbot_mavlink_cmd_health(void);
// Stay-awake command (MAV_CMD_USER_1 = 31010, docs/CHECKIN.md). Accepted unsigned: it only prevents
// sleep. The handler clamps `param1` (0 or out of 1..86400 means 600), calls this hook (implemented
// by native_mavlink.c / the host harness) and acknowledges with result_param2 = seconds.
void openmbot_mavlink_cmd_stay_awake(uint32_t seconds);
