/* SPDX-License-Identifier: MIT */
#pragma once

#include <stdbool.h>
#include <stdint.h>

/* Starter-shield motor driver policy. The shield runs the wheel speed loop itself
 * (car_spd_mode_apiece, expires after MOTOR_SHIELD_MS); the ESP32 only sends a new setpoint
 * when it changes (at most every SHIELD_MOTOR_MIN_US) plus a keep-alive resend every
 * SHIELD_MOTOR_KEEPALIVE_US, which stays below the shield-side expiry. Pure decision logic. */
enum {
    SHIELD_MOTOR_MIN_US = 20000,
    SHIELD_MOTOR_KEEPALIVE_US = 75000,
    SHIELD_MOTOR_EXPIRY_MS = 150,
};

typedef enum { SHIELD_MOTOR_IDLE, SHIELD_MOTOR_SEND_SPEED, SHIELD_MOTOR_SEND_STOP } shield_motor_action_t;

typedef struct {
    float left_rpm, right_rpm;
    int64_t last_us;
    bool sent;
    uint32_t sent_changed, sent_keepalive, suppressed, stops;
} shield_motor_t;

void shield_motor_init(shield_motor_t *m);
// request: a wheel setpoint is active (left/right in rpm); stop: send the stop frame.
shield_motor_action_t shield_motor_decide(shield_motor_t *m, bool request, float left_rpm,
                                          float right_rpm, bool stop, int64_t now_us);
