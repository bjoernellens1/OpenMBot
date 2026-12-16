/* SPDX-License-Identifier: MIT */

#include <string.h>

#include "shield_motor.h"

void shield_motor_init(shield_motor_t *m) {
    memset(m, 0, sizeof(*m));
}

shield_motor_action_t shield_motor_decide(shield_motor_t *m, bool request, float left_rpm,
                                          float right_rpm, bool stop, int64_t now_us) {
    if (!m->stop_pending && (stop || (!request && m->sent))) {
        m->stop_pending = true;
        m->last_stop_us = now_us - SHIELD_MOTOR_MIN_US;
    }
    if (m->stop_pending) {
        if (now_us - m->last_stop_us < SHIELD_MOTOR_MIN_US) {
            return SHIELD_MOTOR_IDLE;
        }
        m->last_stop_us = now_us;
        ++m->stops;
        return SHIELD_MOTOR_SEND_STOP;
    }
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
    return SHIELD_MOTOR_IDLE;
}

void shield_motor_stop_sent(shield_motor_t *m) {
    m->sent = false;
    m->stop_pending = false;
}
