/* SPDX-License-Identifier: MIT */
#pragma once

#include <stdbool.h>
#include <stdint.h>

/* DualShock 4 teleoperation over Bluetooth Classic (Bluepad32 on BTstack, docs/GAMEPAD.md). */
typedef struct {
    bool connected;
    uint8_t mode;       /* gp_mode_t: 0 disconnected, 1 disarmed, 2 armed */
    uint8_t dpad;
    uint8_t misc;
    uint16_t buttons;
    int32_t lx, ly, rx, ry, l2, r2;
    uint32_t age_ms;    /* since the latest report */
} openmbot_gamepad_t;

typedef struct {
    bool connected;
    float rate_hz;
    uint32_t drops;     /* silent gaps above the staleness limit while connected */
} openmbot_gamepad_health_t;

/* Starts the BTstack/Bluepad32 task. Idempotent. */
void openmbot_gamepad_start(void);
/* Pairing window: scan for a controller in pairing mode and replace the stored one. */
void openmbot_gamepad_pair(bool on);
/* Latest state; false until a controller has connected. */
bool openmbot_gamepad_read(openmbot_gamepad_t *out);
openmbot_gamepad_health_t openmbot_gamepad_health(void);
