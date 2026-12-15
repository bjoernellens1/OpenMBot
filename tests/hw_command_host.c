/* SPDX-License-Identifier: MIT */
// Host harness for tests/test_hw_logic.py: the hardware-layer command validation (hw_command.c) with stubbed
// reset and peripheral hooks, plus OPENMBOT_HW packed with the firmware's generated header.
#include <stdint.h>
#include <string.h>

#define MAVLINK_COMM_NUM_BUFFERS 1
#include "../firmware/core/third_party/mavlink/common/mavlink.h"
#include "../firmware/core/mavlink/mavlink_msg_openmbot_hw.h"
#include "../firmware/core/hw_command.h"

static int last_id, last_mode, last_force, calls, result_code;
static uint32_t last_value;

int openmbot_hw_peripheral_set(int id, int mode, uint32_t value, bool force) {
    ++calls;
    last_id = id;
    last_mode = mode;
    last_value = value;
    last_force = force;
    return result_code;
}

bool openmbot_hw_reset_request_level(int level) { return level == 3; }

static int selftest_calls, selftest_motors;
static bool selftest_accept = true;
bool openmbot_selftest_request(bool motors) {
    ++selftest_calls;
    selftest_motors = motors;
    return selftest_accept;
}
void t_selftest(int accept) { selftest_accept = accept != 0; selftest_calls = 0; }
int t_selftest_calls(int *motors) { *motors = selftest_motors; return selftest_calls; }

void t_set_result(int code) { result_code = code; calls = 0; }
int t_calls(void) { return calls; }
int t_last(uint32_t *out) {
    out[0] = (uint32_t)last_id;
    out[1] = (uint32_t)last_mode;
    out[2] = last_value;
    out[3] = (uint32_t)last_force;
    return calls;
}
int t_command(uint16_t command, float p1, float p2, float p3, float p4) {
    return (int)openmbot_hw_command(command, p1, p2, p3, p4, 0.0f);
}
int t_command5(uint16_t command, float p1, float p2, float p3, float p4, float p5) {
    return (int)openmbot_hw_command(command, p1, p2, p3, p4, p5);
}

static int audio_calls, audio_args[4], audio_result;
int openmbot_hw_audio_test(int pin, int hz, int ms, bool keep) {
    ++audio_calls;
    audio_args[0] = pin; audio_args[1] = hz; audio_args[2] = ms; audio_args[3] = keep;
    return audio_result;
}
void t_audio_result(int code) { audio_result = code; audio_calls = 0; }
int t_audio_last(int *out) { memcpy(out, audio_args, sizeof(audio_args)); return audio_calls; }

static int park_hold_ms = -1;
bool openmbot_hw_park_sound(uint32_t hold_ms) { park_hold_ms = (int)hold_ms; return true; }
int t_park_hold_ms(void) { return park_hold_ms; }
int t_known(uint16_t command) { return openmbot_hw_command_known(command); }

int t_pack_hw(uint8_t *out, const uint8_t *actual, const uint8_t *mode) {
    mavlink_message_t message;
    mavlink_msg_openmbot_hw_pack(1, MAV_COMP_ID_AUTOPILOT1, &message, 123456, 0x3FF, 0x400, 5000, -1, 240, 2, 5, 4, 3,
        7, 1, actual, mode);
    return mavlink_msg_to_send_buffer(out, &message);
}
