/* SPDX-License-Identifier: MIT */
// Power-on self-test (POST), native side (docs/SELFTEST.md): boot facts, the checks that need native data (CPU, I2C
// expanders, IMU, shield, battery), the motor twitch under the MOTION_SELFTEST owner, and the record that
// MAVLink reports (OPENMBOT_POST + STATUSTEXT). The orchestration, screen, lights and sounds live in /selftest.py.
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "selftest_logic.h"

typedef struct {
    bool valid;            // a POST has started since power-on (RTC memory)
    bool running;
    uint8_t outcome;       // st_outcome_t
    uint8_t trigger;       // st_trigger_t
    bool motors;           // the motor twitch was part of this run
    uint8_t seq;           // runs since power-on
    uint32_t time_ms;      // robot clock of the last update
    st_counts_t counts;
    uint8_t result[ST_SLOTS];
    uint8_t reason[ST_SLOTS];
} selftest_record_t;

// Snapshot of the latest record (spinlock copy, no allocation). False before the first POST.
bool openmbot_selftest_record(selftest_record_t *out);
// A summary line for STATUSTEXT (at most 50 characters + NUL) that has not been sent yet; severity is the
// MAV_SEVERITY value. The sender calls openmbot_selftest_text_sent() once it went out to a peer.
bool openmbot_selftest_text(char out[51], uint8_t *severity);
void openmbot_selftest_text_sent(void);
// MAV_CMD_USER_3 (31012): ask /selftest.py for a new run. False while a motion owner holds the authority
// (disarmed only) or a request is already pending.
bool openmbot_selftest_request(bool motors);
