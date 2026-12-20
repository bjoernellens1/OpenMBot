// Packs OPENMBOT_SLAM_STATE and OPENMBOT_SLAM_WALL with the firmware's generated headers and prints them as hex
// (tests/test_slam_wire.py compares them with the Python decoder).
#include <stdio.h>
#define MAVLINK_COMM_NUM_BUFFERS 1
#include "../firmware/core/third_party/mavlink/common/mavlink.h"
#include "../firmware/core/mavlink/mavlink_msg_openmbot_slam_state.h"
#include "../firmware/core/mavlink/mavlink_msg_openmbot_slam_wall.h"

static mavlink_message_t message;
static uint8_t buffer[MAVLINK_MAX_PACKET_LEN];

static void emit(const char *name, uint16_t length) {
    printf("%s ", name);
    for (uint16_t i = 0; i < length; ++i) printf("%02x", buffer[i]);
    printf("\n");
}

int main(void) {
    mavlink_msg_openmbot_slam_state_pack(1, MAV_COMP_ID_AUTOPILOT1, &message, 123456789012ULL, 123456000000ULL, 1.5f, -0.25f, 0.75f,
        0.01f, 0.02f, 0.003f, 1.02f, -0.0031f, 4200u, 3u, 1u, 2u, 5u, 7u, 42u, 3u, 1234u, 6000u, 1, 0x4Bu);
    emit("STATE", mavlink_msg_to_send_buffer(buffer, &message));
    mavlink_msg_openmbot_slam_wall_pack(1, MAV_COMP_ID_AUTOPILOT1, &message, 123456789012ULL, 123400000000ULL, 2.5f, -1.5f, 2.5f, 1.75f, 77,
        42, 1234, 1, 3, 3, 1);
    emit("WALL", mavlink_msg_to_send_buffer(buffer, &message));
    return 0;
}
