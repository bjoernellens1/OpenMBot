/* SPDX-License-Identifier: MIT */
// Host harness for firmware/core/native_mavlink_cmd.c: a fake motion authority, a MAVLink parser that
// behaves like native_mavlink.c (its own translation unit, shared signing state through attach), and
// a reply capture. Loaded through ctypes by tests/test_mavlink_m3.py.
#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#include "motion.h"
#include "native_mavlink_cmd.h"

// NVS stubs of control_params.h (control_nvs.c is device-only).
static unsigned param_saves;
bool openmbot_control_params_load(void) { return false; }
bool openmbot_control_params_save(void) { ++param_saves; return true; }
unsigned t_param_saves(void) { return param_saves; }

static struct {
    motion_owner_t owner;
    bool driving, maintenance, armable;
    bool drive_ok;
    motion_stop_t stop;
    int32_t linear, angular;
    uint32_t lifetime;
    uint32_t arms, drives, disarms;
} fake = {.armable = true, .drive_ok = true};
static uint32_t restarts;
static uint8_t replies[32][MAVLINK_MAX_PACKET_LEN];
static uint16_t reply_len[32];
static unsigned reply_count;
static int64_t clock_us;
static int lease_sim;       // emulate motion.c's lease expiry (end-to-end tests)
static int64_t deadline_us;

void openmbot_host_restart(void) { ++restarts; }
static uint32_t stay_awake_calls, stay_awake_seconds;
void openmbot_mavlink_cmd_stay_awake(uint32_t seconds) { ++stay_awake_calls; stay_awake_seconds = seconds; }
uint32_t t_stay_awake_calls(void) { return stay_awake_calls; }
uint32_t t_stay_awake_seconds(void) { return stay_awake_seconds; }

openmbot_motion_status_t openmbot_motion_status(void) {
    return (openmbot_motion_status_t){.owner = fake.owner, .driving = fake.driving,
        .maintenance = fake.maintenance, .stop = fake.stop};
}
static motion_stop_t arm_block;  // power-state gate: MOTION_CHASSIS_OFF / MOTION_BATTERY_CRITICAL / 0
motion_stop_t openmbot_motion_arm_block(void) { return arm_block; }
void t_set_block(int block) { arm_block = (motion_stop_t)block; }
bool openmbot_motion_arm(motion_owner_t owner) {
    if (arm_block != MOTION_IDLE) {
        return false;
    }
    if (!fake.armable || fake.maintenance || fake.owner != 0) {
        return false;
    }
    fake.owner = owner;
    deadline_us = clock_us + 500000;  // motion.c: arm lease 500 ms
    ++fake.arms;
    return true;
}
bool openmbot_motion_drive(motion_owner_t owner, int32_t linear, int32_t angular, uint32_t lifetime) {
    if (owner != fake.owner || !fake.drive_ok) {
        return false;
    }
    fake.linear = linear;
    fake.angular = angular;
    fake.lifetime = lifetime;
    fake.driving = true;
    deadline_us = clock_us + (int64_t)lifetime * 1000;
    fake.stop = MOTION_IDLE;
    ++fake.drives;
    return true;
}
void openmbot_motion_disarm(motion_stop_t reason) {
    fake.owner = 0;
    fake.driving = false;
    fake.stop = reason;
    ++fake.disarms;
}
bool openmbot_motion_disarm_owner(motion_owner_t owner, motion_stop_t reason) {
    if (fake.owner != owner) {
        return false;
    }
    openmbot_motion_disarm(reason);
    return true;
}

static void capture(const mavlink_message_t *message) {
    if (reply_count < 32) {
        reply_len[reply_count] = mavlink_msg_to_send_buffer(replies[reply_count], message);
        ++reply_count;
    }
}

void t_init(const uint8_t *psk) {
    memset(&fake, 0, sizeof(fake));
    fake.armable = fake.drive_ok = true;
    restarts = 0;
    stay_awake_calls = stay_awake_seconds = 0;
    reply_count = 0;
    lease_sim = 0;
    mavlink_status_t *status = mavlink_get_channel_status(MAVLINK_COMM_0);
    memset(status, 0, sizeof(*status));
    openmbot_mavlink_cmd_init(capture, psk);
    openmbot_mavlink_cmd_attach(status);
}

// Parses like native_mavlink.c's receive(); returns the number of messages handed to the handler.
int t_feed(const uint8_t *data, int length, int64_t now_us) {
    static mavlink_message_t message;
    static mavlink_status_t status;
    int handled = 0;
    clock_us = now_us;
    for (int i = 0; i < length; ++i) {
        if (mavlink_parse_char(MAVLINK_COMM_0, data[i], &message, &status) == MAVLINK_FRAMING_OK) {
            openmbot_mavlink_cmd_handle(&message, now_us);
            ++handled;
        }
    }
    return handled;
}
void t_poll(int64_t now_us) {
    clock_us = now_us;
    if (lease_sim && fake.owner != 0 && now_us >= deadline_us) {
        fake.owner = 0;
        fake.driving = false;
        fake.stop = MOTION_EXPIRED;
    }
    openmbot_mavlink_cmd_poll(now_us);
}
void t_lease(int enable) { lease_sim = enable; }
void t_telemetry(int64_t now_us) { openmbot_mavlink_cmd_telemetry(now_us); }

unsigned t_reply_count(void) { return reply_count; }
int t_reply(unsigned index, uint8_t *out) {
    if (index >= reply_count) {
        return -1;
    }
    memcpy(out, replies[index], reply_len[index]);
    return reply_len[index];
}
void t_clear_replies(void) { reply_count = 0; }

void t_set(int armable, int drive_ok, int maintenance, int owner) {
    fake.armable = armable;
    fake.drive_ok = drive_ok;
    fake.maintenance = maintenance;
    if (owner >= 0) {
        fake.owner = owner;
    }
}
// Simulates motion.c ending the arm by itself (expiry, stall).
void t_motion_end(int reason) {
    fake.owner = 0;
    fake.driving = false;
    fake.stop = reason;
}
void t_motion_get(int32_t *out) {
    out[0] = fake.owner; out[1] = fake.driving; out[2] = fake.linear; out[3] = fake.angular;
    out[4] = fake.lifetime; out[5] = fake.arms; out[6] = fake.drives; out[7] = fake.disarms;
    out[8] = fake.stop; out[9] = restarts;
}
void t_health(uint32_t *out) {
    openmbot_mavlink_cmd_health_t health = openmbot_mavlink_cmd_health();
    out[0] = health.refused; out[1] = health.accepted; out[2] = health.bad_signature;
    out[3] = health.silence_stops; out[4] = health.last_reason; out[5] = health.signing;
}
void t_derive(const uint8_t *psk, uint8_t *key) { openmbot_mavlink_cmd_derive_key(psk, key); }
