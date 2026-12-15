/* SPDX-License-Identifier: MIT */
// Authoritative power-state model on the device (docs/POWER.md "Power state"). The acquisition task steps the pure
// derivation (power_state_logic.h) every 250 ms from the shield getters (drivers/mbuild.h), the battery sample, the
// chassis-rail sense, module presence and USB Link traffic, and publishes one snapshot. Everything else reads that
// snapshot: motion (arm refusal, stop), the power manager, MAVLink, the screen/LEDs and the self-test.
//
// Stable API for readers (any task; short spinlock copy, no I/O, no allocation):
//   openmbot_power_state()            the full snapshot below
//   openmbot_power_chassis_off()      true only when the chassis is confidently off (encoders/sonar/colour unavailable)
//   openmbot_power_motion_block()     PS_MOTION_OK / CHASSIS_OFF / BATTERY_CRITICAL
//   openmbot_power_take_message()     one queued transition STATUSTEXT (for the MAVLink task)
// Python: native_core.power_state() and native_core.health()['power_state'] return the same fields as a dict.
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "drivers/mbuild.h"
#include "power_state_logic.h"

typedef struct {
    bool valid;                    // the step ran at least once
    ps_result_t result;            // derived values (operating state, supply, chassis, usb, battery, evidence)
    uint32_t updated_ms;
    uint32_t since_ms;             // when operating_state last changed
    uint32_t changes;              // operating-state changes since boot
    uint32_t critical_ms;          // how long the battery has been continuously critical (0 = not critical)
    // Raw inputs, kept so a host can record what the model saw (the 119/120/121/123 meaning is unconfirmed).
    int32_t battery_raw_mv;        // getter 113 as received, -1 = none
    uint32_t battery_age_ms;
    int16_t getter[MBUILD_POWER_GETTERS];          // 117, 118, 119, 120, 121 (value, -1 none) and 123's first byte
    uint8_t getter123[3];
    uint32_t getter_age_ms[MBUILD_POWER_GETTERS];  // UINT32_MAX = never
    int32_t chassis_mv;            // GPIO33 sense, -1 = none
    uint32_t usb_link_age_ms;      // UINT32_MAX = never
} openmbot_power_state_t;

void openmbot_power_state_step(int64_t now_us);  // acquisition task, every loop pass (rate-limited inside)
openmbot_power_state_t openmbot_power_state(void);
bool openmbot_power_chassis_off(void);
ps_motion_block_t openmbot_power_motion_block(void);
// Pops the oldest queued transition text; returns the MAVLink severity or -1 when none is queued.
int openmbot_power_take_message(char *text, size_t size);
