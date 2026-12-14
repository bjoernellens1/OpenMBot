/* SPDX-License-Identifier: MIT */

#include <string.h>

#include "shield_motor.h"

void shield_motor_init(shield_motor_t *m) {
    memset(m, 0, sizeof(*m));
}

shield_motor_action_t shield_motor_decide(shield_motor_t *m, bool request, float left_rpm,
                                          float right_rpm, bool stop, int64_t now_us) {
    if (request) {
        bool changed = !m->sent || left_rpm != m->left_rpm || right_rpm != m->right_rpm;
        int64_t age = now_us - m->last_us;
        if (changed ? age >= SHIELD_MOTOR_MIN_US : age >= SHIELD_MOTOR_KEEPALIVE_US) {
            m->sent = true;
            m->left_rpm = left_rpm;
            m->right_rpm = right_rpm;
            m->last_us = now_us;
            if (changed) {
                ++m->sent_changed;
            } else {
                ++m->sent_keepalive;
            }
            return SHIELD_MOTOR_SEND_SPEED;
        }
        ++m->suppressed;
    }
    if (stop) {
        m->sent = false;
        ++m->stops;
        return SHIELD_MOTOR_SEND_STOP;
    }
    if (!request) {
        m->sent = false;  // next setpoint goes out immediately
    }
    return SHIELD_MOTOR_IDLE;
}
