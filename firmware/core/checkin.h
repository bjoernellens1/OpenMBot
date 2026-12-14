/* SPDX-License-Identifier: MIT */
// Host check-in (docs/CHECKIN.md): remembers the last ground station across deep sleep so a
// timer-wake boot can say hello to it (unicast) instead of only broadcasting.
#pragma once

#include <stdbool.h>
#include <stdint.h>

// OpenMBot stay-awake command: MAV_CMD_USER_1 (31010), param1 = seconds (0 -> default).
#define OPENMBOT_CMD_STAY_AWAKE 31010
#define OPENMBOT_STAY_AWAKE_DEFAULT_S 600
// Listen window after the check-in heartbeat.
#define OPENMBOT_CHECKIN_LISTEN_MS 3000

// Stores the ground station (IPv4 in network byte order, UDP port in host order) in RTC memory.
// Writes only when the value changed.
void openmbot_checkin_remember(uint32_t addr_be, uint16_t port);
// False when nothing valid is stored (caller falls back to 255.255.255.255:14550).
bool openmbot_checkin_recall(uint32_t *addr_be, uint16_t *port);
