/* SPDX-License-Identifier: MIT */
#include "hw_command.h"

#include <math.h>

bool openmbot_hw_command_known(uint16_t command) {
    return command == OPENMBOT_CMD_PERIPHERAL || command == OPENMBOT_CMD_SELFTEST;
}

static bool whole(float value, float low, float high) {
    return !isnan(value) && value >= low && value <= high && value == floorf(value);
}

hwcmd_result_t openmbot_hw_command(uint16_t command, float p1, float p2, float p3, float p4) {
    if (command == OPENMBOT_CMD_SELFTEST) {
        if (!whole(p1, 0, 1) || p2 != 0.0f || p3 != 0.0f || p4 != 0.0f) {
            return HWCMD_BAD_PARAMS;
        }
        return openmbot_selftest_request(p1 == 1.0f) ? HWCMD_OK : HWCMD_BUSY;
    }
    if (command != OPENMBOT_CMD_PERIPHERAL) {
        return HWCMD_BAD_PARAMS;
    }
    if (!whole(p1, 0, PERIPH_COUNT - 1) || !whole(p2, 0, 2) || !whole(p3, 0, 1000) || !whole(p4, 0, 1)) {
        return HWCMD_BAD_PARAMS;
    }
    const int id = (int)p1;
    const int mode = (int)p2;
    if (id == PERIPH_WIFI && mode == PERIPH_MODE_OFF) {
        return HWCMD_REFUSED;  // switching the radio off over the radio would cut the robot off
    }
    const int result = openmbot_hw_peripheral_set(id, mode, (uint32_t)p3, p4 == 1.0f);
    if (result == 0) {
        return HWCMD_OK;
    }
    return result == -3 ? HWCMD_REFUSED : HWCMD_BAD_PARAMS;
}
