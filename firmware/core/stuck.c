/* SPDX-License-Identifier: MIT */
// See stuck.h. The detector state is owned by the estimator task; other tasks read a published copy.

#include <string.h>

#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "core_state.h"
#include "events.h"
#include "stuck.h"

#define WHEEL_RADIUS_M 0.0325f  // same nominal geometry as estimation.c (STUCK_TRACK_M = 2 * HALF_TRACK_M)
#define DEG_TO_RAD 0.017453292519943295f
#define STALE_US 500000

static portMUX_TYPE lock = portMUX_INITIALIZER_UNLOCKED;
static stuck_t detector;
static bool initialised;
static uint32_t last_sonar_sequence;
static openmbot_stuck_t published;
static stuck_policy_t policy = STUCK_POLICY_DEFAULT;

bool openmbot_stuck_pair(int32_t left_deg, int32_t right_deg, float dt_s, bool gyro_ok, float gyro_rps, bool slip,
    bool accel_ok, float ax_g, float ay_g, float az_g, int64_t now_us) {
    if (!initialised) {
        stuck_reset(&detector);
        initialised = true;
    }
    core_sample_t sonar;
    openmbot_core_snapshot(MBUILD_SONAR, 1, &sonar);
    const bool fresh = sonar.result == MBUILD_SAMPLE && sonar.sequence != last_sonar_sequence
        && openmbot_core_sample_current(MBUILD_SONAR, &sonar, now_us);
    if (fresh) {
        last_sonar_sequence = sonar.sequence;
    }
    const stuck_in_t in = {
        .dt_s = dt_s, .dl_m = (float)left_deg * DEG_TO_RAD * WHEEL_RADIUS_M,
        .dr_m = (float)right_deg * DEG_TO_RAD * WHEEL_RADIUS_M, .gyro_ok = gyro_ok, .gyro_rps = gyro_rps,
        .slip = slip, .accel_ok = accel_ok, .ax_g = ax_g, .ay_g = ay_g, .az_g = az_g,
        .sonar_new = fresh, .sonar_m = fresh ? (float)sonar.wire_value * 0.001f : 0.0f,
    };
    const stuck_state_t before = detector.state;
    const stuck_state_t state = stuck_step(&detector, &in);
    portENTER_CRITICAL(&lock);
    if (state != before || published.updated_us == 0) {
        published.since_us = now_us;
    }
    published.state = state;
    published.evidence = detector.evidence;
    published.conf = detector.conf;
    published.lift_conf = detector.lift_conf;
    published.transitions = detector.transitions;
    published.updated_us = now_us;
    portEXIT_CRITICAL(&lock);
    if (state != before) {
        // At most one event per transition (the detector has hysteresis), 50 characters each.
        if (state == STUCK_STUCK) {
            openmbot_event_post(EV_SEV_WARNING, "stuck: wheels turning, robot not moving");
        } else if (state == STUCK_LIFTED) {
            openmbot_event_post(EV_SEV_WARNING, "lifted: wheels turning, robot off the ground");
        } else if (state == STUCK_SLIPPING) {
            openmbot_event_post(EV_SEV_INFO, "slipping: wheels turn more than the robot moves");
        } else {
            openmbot_event_post(EV_SEV_INFO, "stuck: cleared");
        }
    }
    return state == STUCK_STUCK || state == STUCK_LIFTED;
}

openmbot_stuck_t openmbot_stuck_read(void) {
    portENTER_CRITICAL(&lock);
    openmbot_stuck_t copy = published;
    portEXIT_CRITICAL(&lock);
    if (copy.updated_us == 0 || esp_timer_get_time() - copy.updated_us > STALE_US) {
        copy.state = STUCK_OK;
        copy.evidence = 0;
    }
    return copy;
}

void openmbot_stuck_policy_set(uint32_t grace_ms, bool enabled) {
    portENTER_CRITICAL(&lock);
    policy.grace_ms = grace_ms > 10000 ? 10000 : grace_ms;
    policy.enabled = enabled;
    portEXIT_CRITICAL(&lock);
}

stuck_policy_t openmbot_stuck_policy(void) {
    portENTER_CRITICAL(&lock);
    const stuck_policy_t copy = policy;
    portEXIT_CRITICAL(&lock);
    return copy;
}

int openmbot_stuck_reaction(int64_t now_us) {
    const openmbot_stuck_t s = openmbot_stuck_read();
    const stuck_policy_t p = openmbot_stuck_policy();
    return stuck_reaction(s.state, now_us - s.since_us, now_us - s.updated_us < 200000, &p);
}
