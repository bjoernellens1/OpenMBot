/* SPDX-License-Identifier: MIT */

#include <string.h>

#include "debug_gates.h"

_Atomic uint32_t openmbot_debug_open = DEBUG_GATE_ALL;
_Atomic bool openmbot_debug_active = false;

static const struct {
    const char *name;
    uint32_t bit;
} gates[] = {
    {"encoders", DEBUG_GATE_ENCODERS},
    {"battery", DEBUG_GATE_BATTERY},
    {"ultrasonic", DEBUG_GATE_ULTRASONIC},
    {"quad_color", DEBUG_GATE_QUAD_COLOR},
    {"module_lights", DEBUG_GATE_MODULE_LIGHTS},
    {"mbuild_enum", DEBUG_GATE_MBUILD_ENUM},
    {"motor_frames", DEBUG_GATE_MOTOR_FRAMES},
    {"imu", DEBUG_GATE_IMU},
    {"estimation", DEBUG_GATE_ESTIMATION},
    {"recorder", DEBUG_GATE_RECORDER},
    {"mavlink", DEBUG_GATE_MAVLINK},
    {"display", DEBUG_GATE_DISPLAY},
    {"eyes", DEBUG_GATE_EYES},
};

bool debug_mode_active(void) {
    return atomic_load(&openmbot_debug_active);
}

void debug_mode_set(bool on) {
    atomic_store(&openmbot_debug_active, on);
    atomic_store(&openmbot_debug_open, on ? 0u : DEBUG_GATE_ALL);
}

bool debug_gate_set(uint32_t bit, bool on) {
    if (!debug_mode_active() || (bit & ~DEBUG_GATE_ALL) != 0) {
        return false;
    }
    if (on) {
        atomic_fetch_or(&openmbot_debug_open, bit);
    } else {
        atomic_fetch_and(&openmbot_debug_open, ~bit);
    }
    return true;
}

size_t debug_gate_count(void) {
    return sizeof(gates) / sizeof(gates[0]);
}

const char *debug_gate_name(size_t index) {
    return index < debug_gate_count() ? gates[index].name : NULL;
}

uint32_t debug_gate_bit(size_t index) {
    return index < debug_gate_count() ? gates[index].bit : 0;
}

uint32_t debug_gate_find(const char *name, size_t length) {
    for (size_t i = 0; i < debug_gate_count(); ++i) {
        if (strlen(gates[i].name) == length && memcmp(gates[i].name, name, length) == 0) {
            return gates[i].bit;
        }
    }
    return 0;
}
