/* SPDX-License-Identifier: MIT */
// Cross-protocol exclusion harness: the real motion.c (included, to reach its authority), the real
// native_link.c dispatch (Link USB and TCP sessions) and the real native_mavlink_cmd.c, with ESP-IDF and
// MicroPython stubbed (tests/host_stubs). Loaded through ctypes by tests/test_motion_exclusion.py.
#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#include "motion.c"
#include "native_link.h"
#include "native_mavlink_cmd.h"
#include "core_state.h"

static int64_t clock_us = 1000000;
bool openmbot_control_params_load(void) { return false; }  // NVS (control_nvs.c) is device-only
bool openmbot_control_params_save(void) { return true; }
int64_t esp_timer_get_time(void) { return clock_us; }
void esp_fill_random(void *buffer, size_t length) {
    static uint8_t next = 1;
    for (size_t i = 0; i < length; ++i) { ((uint8_t *)buffer)[i] = next++; }
}
uint32_t esp_rom_crc32_le(uint32_t crc, const uint8_t *buffer, uint32_t length) {
    crc = ~crc;
    for (uint32_t i = 0; i < length; ++i) {
        crc ^= buffer[i];
        for (int bit = 0; bit < 8; ++bit) { crc = (crc >> 1) ^ (0xEDB88320u & -(crc & 1u)); }
    }
    return ~crc;
}
void openmbot_core_snapshot(mbuild_sensor_t first, size_t count, core_sample_t *output) {
    for (size_t i = 0; i < count; ++i) {
        output[i] = (core_sample_t){.result = MBUILD_SAMPLE, .receipt_us = clock_us,
            .stamp_us = clock_us, .wire_value = 0};
    }
}
bool openmbot_core_sample_current(mbuild_sensor_t sensor, const core_sample_t *sample, int64_t now_us) {
    (void)sensor; (void)sample; (void)now_us;
    return true;
}
void openmbot_mavlink_cmd_stay_awake(uint32_t seconds) { (void)seconds; }
void openmbot_uart0_pm_init(void) {}
void openmbot_uart0_pm_tx(void) {}
void openmbot_uart0_pm_service(void) {}
bool openmbot_link_uart_write(const uint8_t *bytes, size_t length) { (void)bytes; (void)length; return true; }
void openmbot_host_restart(void) {}
_Atomic uint32_t openmbot_debug_open = ~0u;
// Power-state gate (power_state.h), set by the test: 0 ok, 1 chassis off, 2 battery critical.
static ps_motion_block_t t_power_block;
ps_motion_block_t openmbot_power_motion_block(void) { return t_power_block; }
void t_set_power_block(int block) { t_power_block = (ps_motion_block_t)block; }

mp_obj_t mp_obj_new_bool(bool v) { (void)v; return 0; }
mp_obj_t mp_obj_new_int_from_uint(uint32_t v) { (void)v; return 0; }
mp_obj_t mp_obj_new_tuple(unsigned n, mp_obj_t *items) { (void)n; (void)items; return 0; }
mp_float_t mp_obj_get_float(mp_obj_t o) { (void)o; return 0; }
bool mp_obj_is_true(mp_obj_t o) { (void)o; return false; }
int mp_type_module;

// ---- MAVLink side
static uint8_t replies[32][MAVLINK_MAX_PACKET_LEN];
static unsigned reply_count;
static void capture(const mavlink_message_t *message) {
    if (reply_count < 32) { mavlink_msg_to_send_buffer(replies[reply_count++], message); }
}

void t_init(const uint8_t *psk) {
    memset(&authority, 0, sizeof(authority));
    authority.watchdog_ok = true;
    c4_output_generation = c4_output_setpoint = c4_output_lease_ms = c4_stop_reason = 0;
    memset(stop_counts, 0, sizeof(stop_counts));
    clock_us = 1000000;
    mavlink_status_t *status = mavlink_get_channel_status(MAVLINK_COMM_0);
    memset(status, 0, sizeof(*status));
    openmbot_mavlink_cmd_init(capture, psk);
    openmbot_mavlink_cmd_attach(status);
    reply_count = 0;
}
void t_time(int64_t us) { clock_us = us; }
// Mirrors the lease and poll steps of control() and the MAVLink task (control() itself loops forever).
void t_tick(int64_t us) {
    clock_us = us;
    // Same order as control(): the chassis gate first, then the lease.
    if (authority.owner && openmbot_motion_arm_block() == MOTION_CHASSIS_OFF) { disarm_locked(MOTION_CHASSIS_OFF); }
    if (authority.owner && us >= authority.deadline_us) { disarm_locked(MOTION_EXPIRED); }
    openmbot_mavlink_cmd_poll(us);
}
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
void t_state(int32_t *out) {
    openmbot_motion_status_t s = openmbot_motion_status();
    out[0] = s.owner; out[1] = s.driving; out[2] = s.stop;
    uint32_t counts[16];
    openmbot_motion_stop_counts(counts);
    uint32_t total = 0;
    for (int i = 0; i < 16; ++i) { total += counts[i]; }
    out[3] = total;
}
void t_python_arm(int32_t *out) { out[0] = openmbot_motion_arm(MOTION_PYTHON); }
void t_gamepad_arm(int32_t *out) { out[0] = openmbot_motion_arm(MOTION_GAMEPAD); }

// ---- Link side: sessions 0 (USB) and 1 (TCP), replies decoded to the first payload byte
static openmbot_link_session_t sessions[2];
static uint32_t sequences[2];
static uint8_t last_payload[2][40];

static bool sink(void *context, const uint8_t *encoded, size_t length) {
    int index = (int)(intptr_t)context;
    uint8_t decoded[64];
    size_t out = 0;
    for (size_t i = 1; i + 1 < length;) {  // the frame has a leading and a trailing 0 delimiter
        uint8_t code = encoded[i++];
        for (uint8_t j = 1; j < code && i < length; ++j) { decoded[out++] = encoded[i++]; }
        if (code < 255 && i + 1 < length) { decoded[out++] = 0; }
    }
    if (out > 14) { memcpy(last_payload[index], decoded + 14, out - 14 > 40 ? 40 : out - 14); }
    return true;
}
void t_link_open(int index) {
    if (index == 1) {
        openmbot_link_session_init_tcp(&sessions[1], sink, (void *)(intptr_t)1);
    } else {
        memset(&sessions[0], 0, sizeof(sessions[0]));
        sessions[0].sink = sink;
        sessions[0].sink_context = (void *)0;
        sessions[0].motion_owner = MOTION_LINK;
    }
    sequences[index] = 0;
}
// Sends one Link request; returns the first payload byte of the reply (the accept flag), -1 if no reply.
int t_link_request(int index, int operation, const uint8_t *payload, int length) {
    uint8_t frame[64];
    frame[0] = 1;
    frame[1] = operation;
    if (operation == 1) { memset(frame + 2, 0, 8); } else { memcpy(frame + 2, sessions[index].session, 8); }
    uint32_t sequence = ++sequences[index];
    for (int i = 0; i < 4; ++i) { frame[10 + i] = sequence >> (8 * i); }
    memcpy(frame + 14, payload, length);
    size_t end = 14 + length;
    uint32_t crc = esp_rom_crc32_le(0, frame, end);
    for (int i = 0; i < 4; ++i) { frame[end + i] = crc >> (8 * i); }
    end += 4;
    uint8_t encoded[64];  // COBS
    size_t out = 1, code_at = 0;
    uint8_t code = 1;
    for (size_t i = 0; i < end; ++i) {
        if (frame[i] == 0) { encoded[code_at] = code; code_at = out++; code = 1; }
        else { encoded[out++] = frame[i]; ++code; }
    }
    encoded[code_at] = code;
    memset(last_payload[index], 0xEE, 4);
    if (!openmbot_link_session_frame(&sessions[index], encoded, out)) { return -2; }
    return last_payload[index][0] == 0xEE ? -1 : last_payload[index][0];
}
