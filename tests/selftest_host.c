/* SPDX-License-Identifier: MIT */
// Host harness for tests/test_selftest.py: packs OPENMBOT_POST with the firmware's generated header.
#include <stdint.h>

#define MAVLINK_COMM_NUM_BUFFERS 1
#include "../firmware/core/third_party/mavlink/common/mavlink.h"
#include "../firmware/core/mavlink/mavlink_msg_openmbot_post.h"

int t_pack_post(uint8_t *out, const uint8_t *results, const uint8_t *reasons) {
    mavlink_message_t message;
    mavlink_msg_openmbot_post_pack(1, MAV_COMP_ID_AUTOPILOT1, &message, 123456, 2, 0, 3, 7, 11, 2, 0, 1,
        results, reasons);
    return mavlink_msg_to_send_buffer(out, &message);
}
