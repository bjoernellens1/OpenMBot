/* SPDX-License-Identifier: MIT */
#include "hw_command.h"

#include <math.h>

bool openmbot_hw_command_known(uint16_t command) {
    return command == OPENMBOT_CMD_PERIPHERAL || command == OPENMBOT_CMD_SELFTEST ||
        command == OPENMBOT_CMD_AUDIO_TEST || command == OPENMBOT_CMD_PARK_SOUND;
}

static bool whole(float value, float low, float high) {
    return !isnan(value) && value >= low && value <= high && value == floorf(value);
}

static hwcmd_result_t audio_test(float p1, float p2, float p3, float p4, float p5) {
    const bool clear = p1 == -1.0f;
    if (!whole(p5, 0, 1) || !whole(p4, 0, 1) || !whole(p3, 0, 5000) || !whole(p1, -1, 27)) {
        return HWCMD_BAD_PARAMS;
    }
    const int pin = (int)p1;
    const bool keep = p5 == 1.0f;
    const int ms = (int)p3;
    if (!clear && pin != 5 && pin != 25 && pin != 26 && pin != 27) {
        return HWCMD_BAD_PARAMS;  // allow-list: the candidates of docs/AUDIO.md
    }
    if (p4 != (pin == 26 ? 1.0f : 0.0f)) {
        return HWCMD_BAD_PARAMS;  // GPIO26 is the LCD SPI MISO: only with the explicit override, never otherwise
    }
    if (ms != 0 && (ms < 50 || !whole(p2, 50, 8000))) {
        return HWCMD_BAD_PARAMS;
    }
    if (ms == 0 && (!keep || p2 != 0.0f)) {
        return HWCMD_BAD_PARAMS;  // no tone: only to store or clear the pin
    }
    if (clear && ms != 0) {
        return HWCMD_BAD_PARAMS;
    }
    switch (openmbot_hw_audio_test(pin, ms == 0 ? 0 : (int)p2, ms, keep)) {
    case 0: return HWCMD_OK;
    case 1: return HWCMD_BUSY;
    case 2: return HWCMD_REFUSED;
    default: return HWCMD_BAD_PARAMS;
    }
}

hwcmd_result_t openmbot_hw_command(uint16_t command, float p1, float p2, float p3, float p4, float p5) {
    if (command == OPENMBOT_CMD_AUDIO_TEST) {
        return audio_test(p1, p2, p3, p4, p5);
    }
    if (p5 != 0.0f) {
        return HWCMD_BAD_PARAMS;
    }
    if (command == OPENMBOT_CMD_PARK_SOUND) {
        if (!whole(p1, 0, 2000) || p2 != 0.0f || p3 != 0.0f || p4 != 0.0f) {
            return HWCMD_BAD_PARAMS;
        }
        return openmbot_hw_park_sound((uint32_t)p1) ? HWCMD_OK : HWCMD_REFUSED;
    }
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
