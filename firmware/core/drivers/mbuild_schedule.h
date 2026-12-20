/* SPDX-License-Identifier: MIT */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "mbuild_engine.h"

/* Request schedule of the shared mBuild UART (docs/DRIVERS.md "Encoder polling"). Pure data and one
 * helper, shared by mbuild.c and the host schedule test (tests/test_mbuild_schedule.py), so the test
 * runs the exact table the firmware uses.
 *
 * Slots: 0 battery, 1 left encoder, 2 right encoder, 3 sonar, 4 shield power getters (rotating).
 * Encoders are priority slots: they always have bus capacity (MBUILD_SCHED_RESERVE of the
 * MBUILD_SCHED_MAX_OUTSTANDING places are theirs) and everything else (battery 1 Hz, power getters,
 * a polled sonar, the colour poll counted as extra) is sent only in the gaps between encoder
 * requests (MBUILD_SCHED_GAP_US clear of the next encoder due time, none of them in flight), unless it
 * has waited MBUILD_SCHED_STARVE_US past its due time. The encoder reply budget is a fraction of the
 * period (measured shield round trip is 1 to 3 ms, docs/TIMING.md); a miss keeps the schedule instead
 * of costing a whole extra period, and a reply that still arrives before the next request is accepted. */
enum {
    MBUILD_SCHED_BATTERY = 0,
    MBUILD_SCHED_LEFT = 1,
    MBUILD_SCHED_RIGHT = 2,
    MBUILD_SCHED_SONAR = 3,
    MBUILD_SCHED_POWER = 4,
    MBUILD_SCHED_MAX_OUTSTANDING = 4,
    MBUILD_SCHED_RESERVE = 2,
    MBUILD_SCHED_GAP_US = 4000,
    MBUILD_SCHED_STARVE_US = 100000,
    MBUILD_SCHED_RIGHT_PHASE_US = 10000,  // right wheel half a period after the left
};

typedef struct {
    uint32_t period_us, timeout_us, max_backoff_us, late_grace_us;
    bool priority;
} mbuild_sched_t;

static const mbuild_sched_t mbuild_sched[MBUILD_ENGINE_SLOTS] = {
    [MBUILD_SCHED_BATTERY] = {1000000, 50000, 0, 0, false},
    [MBUILD_SCHED_LEFT] = {20000, 12000, 0, 7000, true},
    [MBUILD_SCHED_RIGHT] = {20000, 12000, 0, 7000, true},
    // Slow module: no reply within 80 ms, reply within 250 ms (measured). Send again as soon
    // as it answers (at most every 25 ms); after a miss back off up to 500 ms.
    [MBUILD_SCHED_SONAR] = {25000, 300000, 500000, 0, false},
    [MBUILD_SCHED_POWER] = {167000, 50000, 0, 0, false},  // six getters -> the whole set about once a second
};

static inline void mbuild_schedule_policy(mbuild_engine_t *e) {
    mbuild_engine_set_policy(e, MBUILD_SCHED_RESERVE, MBUILD_SCHED_GAP_US, MBUILD_SCHED_STARVE_US);
    for (unsigned i = 0; i < MBUILD_ENGINE_SLOTS; ++i) {
        mbuild_engine_set_priority(e, i, mbuild_sched[i].priority);
        mbuild_engine_set_late_grace(e, i, mbuild_sched[i].late_grace_us);
    }
}
