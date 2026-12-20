/* SPDX-License-Identifier: MIT */

#pragma once

#include <stdatomic.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* Debug mode (docs/DEBUG.md): the low-level periodic activities can be switched off and enabled one
 * by one so each read and sensor can be observed alone. Normally every gate is open. Entering debug
 * mode closes them all. Each activity tests its gate with one atomic load at the top of its pass.
 *
 * Never gated: motion authority, leases, watchdogs, stop frames, the MAVLink heartbeat, Link/USB.
 * Arming is refused while debug mode is active unless ENCODERS and MOTOR_FRAMES are open.
 * Nothing persists: debug mode resets on reboot. */
#define DEBUG_GATE_ENCODERS (1u << 0)
#define DEBUG_GATE_BATTERY (1u << 1)
#define DEBUG_GATE_ULTRASONIC (1u << 2)
#define DEBUG_GATE_QUAD_COLOR (1u << 3)
#define DEBUG_GATE_MODULE_LIGHTS (1u << 4)
#define DEBUG_GATE_MBUILD_ENUM (1u << 5)
#define DEBUG_GATE_MOTOR_FRAMES (1u << 6)
#define DEBUG_GATE_IMU (1u << 7)
#define DEBUG_GATE_ESTIMATION (1u << 8)
#define DEBUG_GATE_RECORDER (1u << 9)
#define DEBUG_GATE_MAVLINK (1u << 10)
#define DEBUG_GATE_DISPLAY (1u << 11)
#define DEBUG_GATE_EYES (1u << 12)
#define DEBUG_GATE_ALL ((1u << 13) - 1u)
#define DEBUG_GATE_ARM_REQUIRED (DEBUG_GATE_ENCODERS | DEBUG_GATE_MOTOR_FRAMES)

extern _Atomic uint32_t openmbot_debug_open;  // bit set = activity runs
extern _Atomic bool openmbot_debug_active;

static inline bool debug_gate_open(uint32_t bit) {
    return (atomic_load_explicit(&openmbot_debug_open, memory_order_relaxed) & bit) != 0;
}

static inline uint32_t debug_gates_mask(void) {
    return atomic_load_explicit(&openmbot_debug_open, memory_order_relaxed);
}

/* Arming (every owner) goes through this. */
static inline bool debug_arm_allowed(void) {
    return (debug_gates_mask() & DEBUG_GATE_ARM_REQUIRED) == DEBUG_GATE_ARM_REQUIRED;
}

bool debug_mode_active(void);
// on: close every gate and mark debug mode active; off: open every gate.
void debug_mode_set(bool on);
// Open or close one gate; false when debug mode is off (gates only change inside debug mode).
bool debug_gate_set(uint32_t bit, bool on);
size_t debug_gate_count(void);
const char *debug_gate_name(size_t index);  // NULL past the end
uint32_t debug_gate_bit(size_t index);
// Case-sensitive lookup of a gate name; 0 when unknown.
uint32_t debug_gate_find(const char *name, size_t length);
