/* SPDX-License-Identifier: MIT */

#pragma once

#include <stdbool.h>
#include <stdint.h>

typedef struct {
    uint32_t tx;
    uint32_t rx;
    bool peer;
    bool bt_profile;  // reduced stream rates while Bluetooth is powered
    uint32_t stack_free;
} openmbot_mavlink_health_t;

// Starts the MAVLink 2 UDP task (docs/MAVLINK.md). Idempotent; Wi-Fi may come up later.
void openmbot_mavlink_start(uint16_t port);
openmbot_mavlink_health_t openmbot_mavlink_health(void);
