/* SPDX-License-Identifier: MIT */
// MAVLink 2 stage M3: managed motion over MAVLink, see docs/MAVLINK.md.
//
// Safety model (mirrors OpenMBot Link, no new authority):
//  - arm, drive and reboot need a message signed with the key derived from the Link key and a fresh
//    signing timestamp (the generated library rejects replays per sysid/compid/link stream);
//  - disarm, a zero setpoint and a zero MANUAL_CONTROL are accepted unsigned: stopping is always safe;
//  - motion.c stays the only authority: one owner at a time, a 300 ms lease renewed by each setpoint,
//    and the stall and expiry watchdogs. Here the owner also needs an authenticated message every 250 ms.
// Everything runs on the MAVLink task: no allocation, no locks, constant-time validation.

#include <math.h>
#include <string.h>

#include "native_mavlink_cmd.h"

#ifdef OPENMBOT_HOST_TEST
void openmbot_host_restart(void);  // tests/mavlink_cmd_host.c
#else
#include "esp_system.h"
#include "esp_timer.h"
#endif

#include "motion.h"
#include "checkin.h"  // OPENMBOT_CMD_STAY_AWAKE
#include "control_params.h"  // PARAM_* access to the motion control parameters (docs/CONTROL.md)

#define SYSTEM_ID 1
#define MAX_LINEAR_MPS 0.85f      // motion.c MAX_LINEAR_MM_S
#define MAX_ANGULAR_RPS 4.0f      // motion.c MAX_ANGULAR_MRAD_S
#define REFUSE_TEXT_US 500000     // at most one STATUSTEXT per refusal burst
#define BODY_FRAMES_OK(f) ((f) == MAV_FRAME_BODY_FRD || (f) == MAV_FRAME_BODY_OFFSET_NED)

static openmbot_mavlink_cmd_send_t send_hook;
static mavlink_signing_t signing;
static mavlink_signing_streams_t streams;
static mavlink_message_t reply;
static openmbot_mavlink_cmd_health_t health;

// The MAVLink source that armed, and the last authenticated message from it.
static bool owned;
static uint32_t owner_sysid;
static uint8_t owner_compid;
static int64_t last_owner_us;
static int64_t last_text_us;

static const char *const reason_names[MAVCMD_REASON_COUNT] = {
    "ok", "unsigned", "bad params", "busy", "maintenance", "not ready", "not armed", "bad frame",
    "bad mask", "out of range", "not owner", "no key", "motion refused", "armed", "unsupported", "chassis off",
    "battery critical",
};
static const char *const stop_names[] = {
    "idle", "requested", "expired", "encoder stale", "wheel stalled", "session changed", "vm reset",
    "maintenance", "watchdog", "link lost", "chassis off", "battery critical",
};

// Both accept every unsigned message: the verdict is read from `signing.last_status` after the parse,
// because the library also lets a badly signed packet through when this callback returns true.
static bool accept_unsigned(const mavlink_status_t *status, uint32_t msgid) {
    (void)status;
    (void)msgid;
    return true;
}

void openmbot_mavlink_cmd_derive_key(const uint8_t psk[32], uint8_t key[32]) {
    static const char label[] = "openmbot-mavlink-sign";
    mavlink_sha256_ctx ctx;
    mavlink_sha256_init(&ctx);
    mavlink_sha256_update(&ctx, label, sizeof(label) - 1);
    mavlink_sha256_update(&ctx, psk, 32);
    uint8_t unused[6];
    mavlink_sha256_final_48(&ctx, unused);  // leaves the complete digest words in ctx.counter
    for (unsigned i = 0; i < 8; ++i) {
        key[4 * i] = ctx.counter[i] >> 24;
        key[4 * i + 1] = ctx.counter[i] >> 16;
        key[4 * i + 2] = ctx.counter[i] >> 8;
        key[4 * i + 3] = ctx.counter[i];
    }
}

void openmbot_mavlink_cmd_attach(mavlink_status_t *status) {
    status->signing = &signing;
    status->signing_streams = &streams;
}

void openmbot_mavlink_cmd_init(openmbot_mavlink_cmd_send_t send, const uint8_t psk[32]) {
    send_hook = send;
    memset(&streams, 0, sizeof(streams));
    memset(&signing, 0, sizeof(signing));
    signing.accept_unsigned_callback = accept_unsigned;
    memset(&health, 0, sizeof(health));
    owned = false;
    last_text_us = -REFUSE_TEXT_US;
    health.signing = psk != NULL;
    if (psk != NULL) {
        openmbot_mavlink_cmd_derive_key(psk, signing.secret_key);
    }
    openmbot_mavlink_cmd_attach(mavlink_get_channel_status(MAVLINK_COMM_0));
}

openmbot_mavlink_cmd_health_t openmbot_mavlink_cmd_health(void) {
    return health;
}

static void transmit(void) {
    if (send_hook != NULL) {
        send_hook(&reply);
    }
}

// Acknowledgements of authenticated requests are signed so the host can tell them from spoofed ones.
static void ack(uint16_t command, uint8_t result, mavcmd_reason_t reason, uint32_t target, uint8_t target_comp,
        bool sign) {
    sign = sign && health.signing && signing.timestamp != 0;
    if (sign) {
        signing.flags |= MAVLINK_SIGNING_FLAG_SIGN_OUTGOING;
    }
    mavlink_msg_command_ack_pack(SYSTEM_ID, MAV_COMP_ID_AUTOPILOT1, &reply, command, result, 0, reason,
        target, target_comp);
    signing.flags &= (uint8_t)~MAVLINK_SIGNING_FLAG_SIGN_OUTGOING;
    transmit();
}

static void status_text(const char *prefix, const char *what, uint8_t severity) {
    char text[50];
    size_t used = 0;
    for (const char *p = prefix; *p != '\0' && used < sizeof(text) - 1; ++p) {
        text[used++] = *p;
    }
    for (const char *p = what; *p != '\0' && used < sizeof(text) - 1; ++p) {
        text[used++] = *p;
    }
    memset(text + used, 0, sizeof(text) - used);
    mavlink_msg_statustext_pack(SYSTEM_ID, MAV_COMP_ID_AUTOPILOT1, &reply, severity, text, 0, 0);
    transmit();
}

static void named_value(const char *name, int32_t value, int64_t now_us) {
    char field[10] = {0};
    memcpy(field, name, strnlen(name, sizeof(field)));
    mavlink_msg_named_value_int_pack(SYSTEM_ID, MAV_COMP_ID_AUTOPILOT1, &reply, (uint32_t)(now_us / 1000),
        field, value);
    transmit();
}

static void refuse(mavcmd_reason_t reason, int64_t now_us, bool announce) {
    ++health.refused;
    health.last_reason = reason;
    if (announce && now_us - last_text_us >= REFUSE_TEXT_US) {
        last_text_us = now_us;
        status_text("M3 refuse: ", reason_names[reason], MAV_SEVERITY_WARNING);
    }
}

static bool same_source(const mavlink_message_t *message) {
    return owned && message->sysid == owner_sysid && message->compid == owner_compid;
}

static mavcmd_reason_t arm_refusal(void) {
    openmbot_motion_status_t status = openmbot_motion_status();
    if (status.maintenance) {
        return MAVCMD_MAINTENANCE;
    }
    if (status.owner != 0) {
        return MAVCMD_BUSY;
    }
    switch (openmbot_motion_arm_block()) {
    case MOTION_CHASSIS_OFF: return MAVCMD_CHASSIS_OFF;
    case MOTION_BATTERY_CRITICAL: return MAVCMD_BATTERY_CRITICAL;
    default: return MAVCMD_NOT_READY;
    }
}

#ifndef OPENMBOT_HOST_TEST
static void restart_cb(void *arg) {
    (void)arg;
    esp_restart();
}
#endif

static void command_long(const mavlink_message_t *message, bool authentic, int64_t now_us) {
    mavlink_command_long_t command;
    mavlink_msg_command_long_decode(message, &command);
    bool for_us = (command.target_system == SYSTEM_ID || command.target_system == 0)
        && (command.target_component == MAV_COMP_ID_AUTOPILOT1 || command.target_component == 0);
    if (!for_us) {
        return;
    }
    uint32_t source = message->sysid;
    uint8_t source_comp = message->compid;
    if (command.command == OPENMBOT_CMD_STAY_AWAKE) {
        // Harmless without a signature (only prevents sleep); handled here so no UNSUPPORTED ack follows.
        uint32_t seconds = command.param1 >= 1.0f && command.param1 <= 86400.0f
            ? (uint32_t)command.param1 : OPENMBOT_STAY_AWAKE_DEFAULT_S;
        openmbot_mavlink_cmd_stay_awake(seconds);
        ack(command.command, MAV_RESULT_ACCEPTED, (mavcmd_reason_t)seconds, source, source_comp, false);
        return;
    }
    if (command.command == MAV_CMD_COMPONENT_ARM_DISARM) {
        if (command.param1 == 0.0f) {
            // Stopping is always safe, signed or not, and mirrors Link STOP (disarms whoever holds motion).
            owned = false;
            openmbot_motion_disarm(MOTION_REQUESTED_STOP);
            ack(command.command, MAV_RESULT_ACCEPTED, MAVCMD_OK, source, source_comp, authentic);
            return;
        }
        mavcmd_reason_t reason = MAVCMD_OK;
        if (command.param1 != 1.0f || command.param2 != 0.0f) {
            reason = MAVCMD_BAD_PARAMS;  // no force-arm: param2 must be 0
        } else if (!health.signing) {
            reason = MAVCMD_NO_KEY;
        } else if (!authentic) {
            reason = MAVCMD_UNSIGNED;
        } else if (owned && same_source(message) && openmbot_motion_status().owner == MOTION_MAVLINK) {
            // Idempotent for the source that already holds the arm (a lost ack): no new authority.
            ++health.accepted;
            ack(command.command, MAV_RESULT_ACCEPTED, MAVCMD_OK, source, source_comp, true);
            return;
        } else if (openmbot_motion_arm(MOTION_MAVLINK)) {
            owned = true;
            owner_sysid = message->sysid;
            owner_compid = message->compid;
            last_owner_us = now_us;
            ++health.accepted;
            ack(command.command, MAV_RESULT_ACCEPTED, MAVCMD_OK, source, source_comp, true);
            return;
        } else {
            reason = arm_refusal();
        }
        refuse(reason, now_us, reason == MAVCMD_CHASSIS_OFF || reason == MAVCMD_BATTERY_CRITICAL);
        ack(command.command, reason == MAVCMD_BUSY || reason == MAVCMD_MAINTENANCE || reason == MAVCMD_NOT_READY
            || reason == MAVCMD_CHASSIS_OFF || reason == MAVCMD_BATTERY_CRITICAL
            ? MAV_RESULT_TEMPORARILY_REJECTED : MAV_RESULT_DENIED, reason, source, source_comp, authentic);
        return;
    }
    if (command.command == MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN) {
        mavcmd_reason_t reason = MAVCMD_OK;
        if (command.param1 != 1.0f || command.param2 != 0.0f || command.param3 != 0.0f) {
            reason = MAVCMD_BAD_PARAMS;  // reboot the autopilot only; no shutdown, no companion reboot
        } else if (!health.signing) {
            reason = MAVCMD_NO_KEY;
        } else if (!authentic) {
            reason = MAVCMD_UNSIGNED;
        } else {
            openmbot_motion_status_t status = openmbot_motion_status();
            if (status.owner != 0 || status.driving) {
                reason = MAVCMD_ARMED;  // same rule as Link REBOOT: only while disarmed
            }
        }
        if (reason != MAVCMD_OK) {
            refuse(reason, now_us, false);
            ack(command.command, reason == MAVCMD_ARMED ? MAV_RESULT_TEMPORARILY_REJECTED : MAV_RESULT_DENIED,
                reason, source, source_comp, authentic);
            return;
        }
        ++health.accepted;
        ack(command.command, MAV_RESULT_ACCEPTED, MAVCMD_OK, source, source_comp, true);
        #ifdef OPENMBOT_HOST_TEST
        openmbot_host_restart();
        #else
        // Same safe path as Link REBOOT: disarmed first, then the chip restarts into the confirmed slot.
        static esp_timer_handle_t timer;
        const esp_timer_create_args_t args = {.callback = restart_cb, .name = "mav_reboot"};
        openmbot_motion_disarm(MOTION_MAINTENANCE);
        if (timer != NULL || esp_timer_create(&args, &timer) == ESP_OK) {
            esp_timer_start_once(timer, MAVCMD_REBOOT_DELAY_MS * 1000);
        }
        #endif
        return;
    }
    // No other command is implemented in M3.
    ack(command.command, MAV_RESULT_UNSUPPORTED, MAVCMD_UNSUPPORTED, source, source_comp, false);
}

// ---- Control parameters over the MAVLink parameter protocol (docs/CONTROL.md) ----
// PARAM_REQUEST_LIST / PARAM_REQUEST_READ are answered to anyone (read-only); PARAM_SET needs a verified
// signature and no motion owner. "CTL_SAVE" = 1 stores the set in NVS, "CTL_RESET" = 1 restores the
// defaults and stores them. The reply is always a PARAM_VALUE with the value now in force.
static void param_value(unsigned index, const char *name_override, float value) {
    char id[17] = {0};
    if (name_override != NULL) {
        strncpy(id, name_override, 16);
    } else if (!openmbot_control_param_name(index, id)) {
        return;
    }
    mavlink_msg_param_value_pack(SYSTEM_ID, MAV_COMP_ID_AUTOPILOT1, &reply, id, value, MAV_PARAM_TYPE_REAL32,
        (uint16_t)openmbot_control_param_total(), (uint16_t)index);
    transmit();
}

static void param_send(unsigned index) {
    float value;
    if (openmbot_control_param_get(index, &value)) {
        param_value(index, NULL, value);
    }
}

static bool param_target_ok(uint8_t system, uint8_t component) {
    return (system == SYSTEM_ID || system == 0) && (component == MAV_COMP_ID_AUTOPILOT1 || component == 0);
}

static void param_request_read(const mavlink_message_t *message) {
    mavlink_param_request_read_t request;
    mavlink_msg_param_request_read_decode(message, &request);
    if (!param_target_ok(request.target_system, request.target_component)) {
        return;
    }
    int index = request.param_index;
    if (index < 0) {
        char id[17] = {0};
        memcpy(id, request.param_id, 16);
        index = openmbot_control_param_index(id);
    }
    if (index >= 0) {
        param_send((unsigned)index);
    }
}

static void param_request_list(const mavlink_message_t *message) {
    mavlink_param_request_list_t request;
    mavlink_msg_param_request_list_decode(message, &request);
    if (!param_target_ok(request.target_system, request.target_component)) {
        return;
    }
    for (unsigned i = 0; i < openmbot_control_param_total(); ++i) {
        param_send(i);
    }
}

static void param_set(const mavlink_message_t *message, bool authentic, int64_t now_us) {
    mavlink_param_set_t request;
    mavlink_msg_param_set_decode(message, &request);
    if (!param_target_ok(request.target_system, request.target_component)) {
        return;
    }
    char id[17] = {0};
    memcpy(id, request.param_id, 16);
    const openmbot_motion_status_t status = openmbot_motion_status();
    mavcmd_reason_t reason = MAVCMD_OK;
    if (!health.signing) {
        reason = MAVCMD_NO_KEY;
    } else if (!authentic) {
        reason = MAVCMD_UNSIGNED;
    } else if (status.owner != 0 || status.driving) {
        reason = MAVCMD_BUSY;  // never retune while the robot may move
    }
    const bool command = strcmp(id, "CTL_SAVE") == 0 || strcmp(id, "CTL_RESET") == 0;
    const int index = command ? -1 : openmbot_control_param_index(id);
    if (reason == MAVCMD_OK && !command && (index < 0 || (unsigned)index >= CTL_PARAM_COUNT)) {
        reason = MAVCMD_BAD_PARAMS;
    }
    if (reason == MAVCMD_OK && command) {
        float done = 0.0f;
        if (request.param_value == 1.0f) {
            if (id[4] == 'R') {  // CTL_RESET
                openmbot_control_params_reset();
            }
            done = openmbot_control_params_save() ? 1.0f : 0.0f;
        }
        ++health.accepted;
        param_value(0, id, done);
        return;
    }
    if (reason == MAVCMD_OK && !openmbot_control_param_set((unsigned)index, request.param_value)) {
        reason = MAVCMD_OUT_OF_RANGE;  // outside the table bounds, NaN or a cross-field rule
    }
    if (reason == MAVCMD_OK) {
        ++health.accepted;
    } else {
        refuse(reason, now_us, true);
    }
    if (index >= 0) {
        param_send((unsigned)index);  // the value in force, changed or not
    }
}

static void set_position_target(const mavlink_message_t *message, bool authentic, int64_t now_us) {
    mavlink_set_position_target_local_ned_t target;
    mavlink_msg_set_position_target_local_ned_decode(message, &target);
    if ((target.target_system != SYSTEM_ID && target.target_system != 0)
            || (target.target_component != MAV_COMP_ID_AUTOPILOT1 && target.target_component != 0)) {
        return;
    }
    bool ignore_drive = (target.type_mask & ~MAVCMD_TYPE_MASK_DONT_CARE) != MAVCMD_TYPE_MASK;
    float vx = target.vx;
    float yaw_rate = target.yaw_rate;
    // A zero velocity request is a stop (as on Link): accepted from anyone, checked first.
    if (!ignore_drive && BODY_FRAMES_OK(target.coordinate_frame) && vx == 0.0f && yaw_rate == 0.0f) {
        owned = false;
        openmbot_motion_disarm(MOTION_REQUESTED_STOP);
        return;
    }
    mavcmd_reason_t reason = MAVCMD_OK;
    if (!health.signing) {
        reason = MAVCMD_NO_KEY;
    } else if (!authentic) {
        reason = MAVCMD_UNSIGNED;
    } else if (!BODY_FRAMES_OK(target.coordinate_frame)) {
        reason = MAVCMD_BAD_FRAME;
    } else if (ignore_drive) {
        reason = MAVCMD_BAD_MASK;
    } else if (!(fabsf(vx) <= MAX_LINEAR_MPS) || !(fabsf(yaw_rate) <= MAX_ANGULAR_RPS)) {
        reason = MAVCMD_OUT_OF_RANGE;  // also catches NaN
    } else if (!owned) {
        reason = MAVCMD_NOT_ARMED;
    } else if (!same_source(message)) {
        reason = MAVCMD_NOT_OWNER;
    } else {
        // FRD yaw rate is clockwise positive; the motion authority is counter-clockwise positive.
        int32_t linear_mm_s = (int32_t)lroundf(vx * 1000.0f);
        int32_t angular_mrad_s = (int32_t)lroundf(-yaw_rate * 1000.0f);
        if (linear_mm_s == 0 && angular_mrad_s == 0) {
            owned = false;
            openmbot_motion_disarm(MOTION_REQUESTED_STOP);
            return;
        }
        if (openmbot_motion_drive(MOTION_MAVLINK, linear_mm_s, angular_mrad_s, MAVCMD_LEASE_MS)) {
            ++health.accepted;
            return;
        }
        reason = MAVCMD_MOTION_REFUSED;
    }
    refuse(reason, now_us, true);
}

void openmbot_mavlink_cmd_handle(const mavlink_message_t *message, int64_t now_us) {
    // The library marks a packet verified only when its signature, stream timestamp and key all passed.
    bool flagged = (message->incompat_flags & MAVLINK_IFLAG_SIGNED) != 0;
    bool authentic = flagged && health.signing && signing.last_status == MAVLINK_SIGNING_STATUS_OK;
    if (flagged && !authentic) {
        ++health.bad_signature;
    }
    signing.last_status = MAVLINK_SIGNING_STATUS_NONE;

    if (authentic && same_source(message)) {
        last_owner_us = now_us;  // any authenticated message from the owner (setpoint, signed heartbeat)
    }
    switch (message->msgid) {
    case MAVLINK_MSG_ID_COMMAND_LONG:
        command_long(message, authentic, now_us);
        break;
    case MAVLINK_MSG_ID_SET_POSITION_TARGET_LOCAL_NED:
        set_position_target(message, authentic, now_us);
        break;
    case MAVLINK_MSG_ID_PARAM_REQUEST_READ:
        param_request_read(message);
        break;
    case MAVLINK_MSG_ID_PARAM_REQUEST_LIST:
        param_request_list(message);
        break;
    case MAVLINK_MSG_ID_PARAM_SET:
        param_set(message, authentic, now_us);
        break;
    case MAVLINK_MSG_ID_MANUAL_CONTROL: {
        mavlink_manual_control_t control;
        mavlink_msg_manual_control_decode(message, &control);
        if ((control.target == SYSTEM_ID || control.target == 0) && control.x == 0 && control.y == 0
                && control.z == 0 && control.r == 0 && control.buttons == 0) {
            owned = false;
            openmbot_motion_disarm(MOTION_REQUESTED_STOP);  // all zero is an immediate stop
        }
        break;
    }
    default:
        break;
    }
}

void openmbot_mavlink_cmd_poll(int64_t now_us) {
    if (!owned) {
        return;
    }
    openmbot_motion_status_t status = openmbot_motion_status();
    if (status.owner != MOTION_MAVLINK) {
        // Lease expiry, stall, maintenance or an explicit stop ended our arm: tell the host once.
        owned = false;
        uint8_t reason = (uint8_t)status.stop;
        if (reason < sizeof(stop_names) / sizeof(stop_names[0])) {
            status_text("M3 stop: ", stop_names[reason], MAV_SEVERITY_NOTICE);
        }
        named_value("om_stop", reason, now_us);
        return;
    }
    if (now_us - last_owner_us > MAVCMD_SILENCE_US) {
        owned = false;
        if (openmbot_motion_disarm_owner(MOTION_MAVLINK, MOTION_LINK_LOST)) {
            ++health.silence_stops;
            status_text("M3 stop: ", stop_names[MOTION_LINK_LOST], MAV_SEVERITY_NOTICE);
            named_value("om_stop", MOTION_LINK_LOST, now_us);
        }
    }
}

void openmbot_mavlink_cmd_telemetry(int64_t now_us) {
    openmbot_motion_status_t status = openmbot_motion_status();
    named_value("om_refused", (int32_t)health.refused, now_us);
    named_value("om_lastref", health.last_reason, now_us);
    named_value("om_stop", (int32_t)status.stop, now_us);
    named_value("om_badsig", (int32_t)health.bad_signature, now_us);
    named_value("om_owner", (int32_t)status.owner, now_us);
}
