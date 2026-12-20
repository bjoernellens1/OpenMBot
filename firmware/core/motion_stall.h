/* SPDX-License-Identifier: MIT */
#pragma once

#include <stdbool.h>
#include <stdint.h>

/* Wheel stall rule of the physical motion authority. Pure integer C, header only: the same file is
 * compiled on the host by tests/test_motion_stall.py against the sample stream of the pipelined
 * mBuild engine. receipt_us is the monotonic read time of the encoder reply (one device base,
 * never back-dated); wire_value is the body-forward degrees (right encoder negated at decode). */

// Silence after the last progress that disarms a moving wheel.
#ifndef STALL_TIMEOUT_US
#define STALL_TIMEOUT_US 220000
#endif
// First progress after a (re)start. The shield spins up from standstill in 130 ms or more
// (measured, 0.06 m/s), then the next encoder reply has to arrive: a cold start needs more than
// the running timeout, otherwise every arm + drive disarms before the wheel is seen to move.
// The QEMU peer reacts at once and keeps the running timeout (motion.c).
#ifndef STALL_START_TIMEOUT_US
#define STALL_START_TIMEOUT_US 450000
#endif

typedef struct {
    int32_t base_value;        // wire_value at the last progress (or at the start)
    int64_t base_receipt_us;   // receipt of that sample: only newer samples are examined
    int64_t last_progress_us;  // receipt time of the last progress (drive time before the first)
    int8_t sign;               // commanded direction, 0 = not monitored
    bool moved;                // progress seen since the start
} stall_watch_t;

static inline void stall_start(stall_watch_t *w, int32_t value, int64_t receipt_us, int64_t now_us, int8_t sign) {
    w->base_value = value;
    w->base_receipt_us = receipt_us;
    w->last_progress_us = now_us;
    w->sign = sign;
    w->moved = false;
}

// Feed the newest encoder sample; true when the wheel has not progressed for too long.
static inline bool stall_update(stall_watch_t *w, int32_t value, int64_t receipt_us, int64_t now_us) {
    if (w->sign == 0) {
        return false;
    }
    if (receipt_us > w->base_receipt_us) {
        // Difference in the modulo-2^32 shield angle domain.
        int32_t delta = (int32_t)((uint32_t)value - (uint32_t)w->base_value);
        if ((w->sign > 0 && delta > 0) || (w->sign < 0 && delta < 0)) {
            // Progress is stamped with the receipt, but never later than now.
            w->last_progress_us = receipt_us < now_us ? receipt_us : now_us;
            w->base_value = value;
            w->base_receipt_us = receipt_us;
            w->moved = true;
        }
    }
    return now_us - w->last_progress_us >= (w->moved ? STALL_TIMEOUT_US : STALL_START_TIMEOUT_US);
}
