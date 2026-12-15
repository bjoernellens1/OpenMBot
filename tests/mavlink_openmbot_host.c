/* SPDX-License-Identifier: MIT */
// Host harness: packs the private OPENMBOT_* messages with the firmware's generated headers
// (firmware/core/mavlink/) and prints each packet as hex; compiled by tests/test_mavlink_openmbot.py.
#include <stdio.h>
#include <stdlib.h>
#include <time.h>

#define MAVLINK_COMM_NUM_BUFFERS 1
#include "../firmware/core/third_party/mavlink/common/mavlink.h"
#include "../firmware/core/mavlink/mavlink_msg_openmbot_presentation.h"
#include "../firmware/core/mavlink/mavlink_msg_openmbot_state.h"

static mavlink_message_t message;
static uint8_t buffer[MAVLINK_MAX_PACKET_LEN];

static uint16_t state(void) {
    const uint8_t colour[4] = {10, 20, 30, 40};
    mavlink_msg_openmbot_state_pack(1, MAV_COMP_ID_AUTOPILOT1, &message, 123456, -0.5f, colour, 4, 3, 0x0D);
    return mavlink_msg_to_send_buffer(buffer, &message);
}

static uint16_t presentation(void) {
    uint8_t led[15], eyes[8];
    for (int i = 0; i < 15; ++i) led[i] = (uint8_t)(i * 10);
    for (int i = 0; i < 8; ++i) eyes[i] = (uint8_t)(i * 5);
    mavlink_msg_openmbot_presentation_pack(1, MAV_COMP_ID_AUTOPILOT1, &message, 777000, 42, 7, 0xBEEF, 880, 120,
        led, eyes, 5, 50, 1, 3);
    return mavlink_msg_to_send_buffer(buffer, &message);
}

static void emit(const char *name, uint16_t length) {
    printf("%s ", name);
    for (uint16_t i = 0; i < length; ++i) printf("%02x", buffer[i]);
    printf("\n");
}

// Nanoseconds per pack of both messages (the whole per-change cost of the send path, minus sendto).
static double bench(long iterations) {
    struct timespec a, b;
    clock_gettime(CLOCK_MONOTONIC, &a);
    for (long i = 0; i < iterations; ++i) {
        state();
        presentation();
    }
    clock_gettime(CLOCK_MONOTONIC, &b);
    return ((b.tv_sec - a.tv_sec) * 1e9 + (b.tv_nsec - a.tv_nsec)) / (double)iterations;
}

int main(int argc, char **argv) {
    if (argc > 1) {
        printf("%.1f\n", bench(atol(argv[1])));
        return 0;
    }
    emit("STATE", state());
    emit("PRESENTATION", presentation());
    return 0;
}
