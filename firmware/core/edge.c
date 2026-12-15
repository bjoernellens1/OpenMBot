/* SPDX-License-Identifier: MIT */

#include <math.h>

#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "edge.h"
#include "edge_logic.h"
#include "estimation.h"
#include "events.h"
#include "quad_color.h"
#if OPENMBOT_HW
#include "power_state.h"
#endif

#define POSE_MAX_AGE_US 100000
#define PAIR_MAX_AGE_US 150000
#define MAX_OVERRIDE_MS 5000

static portMUX_TYPE lock = portMUX_INITIALIZER_UNLOCKED;
static edge_t state = {.enabled = true, .sensitivity = EDGE_SENS_NORMAL};  // owned by the motion task
// Requests from other tasks, applied at the next tick.
static bool cfg_enabled = true;
static uint8_t cfg_sensitivity = EDGE_SENS_NORMAL;
static int64_t cfg_override_until_us;
static int64_t applied_override_us;
static volatile bool blocked;
static openmbot_edge_health_t health;

bool openmbot_edge_tick(int64_t now_us, bool driving, int32_t linear_mm_s) {
    portENTER_CRITICAL(&lock);
    const bool enabled = cfg_enabled;
    const uint8_t sensitivity = cfg_sensitivity;
    const int64_t override_until = cfg_override_until_us;
    portEXIT_CRITICAL(&lock);
    if (enabled != state.enabled || sensitivity != state.sensitivity) {
        edge_set_policy(&state, enabled, sensitivity);
    }
    if (override_until != applied_override_us) {
        applied_override_us = override_until;
        edge_override(&state, override_until);
    }

    edge_in_t in = {.now_us = now_us, .driving = driving, .cmd_linear_mps = (float)linear_mm_s * 0.001f};

    int64_t receipt_us = 0;
    uint32_t sequence = 0;
    const bool any = quad_color_read(&g_quad_color, in.color, &receipt_us, &sequence);
    in.color_valid = any && now_us - receipt_us < quad_color_fresh_us(&g_quad_color);
    #if OPENMBOT_HW
    in.color_valid = in.color_valid && !openmbot_power_chassis_off();  // unpowered mBuild chain: no evidence
    #endif

    const openmbot_attitude_t attitude = openmbot_attitude_read();
    in.pose_valid = attitude.valid && now_us - attitude.time_us < POSE_MAX_AGE_US;
    in.pitch_rad = attitude.pitch_rad;
    in.pitch_rate_rps = attitude.pitch_rate_rps;

    const openmbot_estimation_t wheel = openmbot_estimation_read();
    const bool pair_fresh = wheel.valid && now_us - wheel.time_us < PAIR_MAX_AGE_US;
    in.v_valid = pair_fresh && wheel.rate_valid;
    in.v_mps = wheel.v_mps;
    const openmbot_fusion_t fusion = openmbot_fusion_read();
    in.accel_valid = pair_fresh && fusion.gyro_fresh;
    in.accel_g = fusion.accel_g;

    const uint32_t before = state.n_pre + state.n_at + state.n_fall;
    const edge_event_t event = edge_step(&state, &in);
    const bool stop = event != EDGE_NONE && driving && (event == EDGE_FALL || linear_mm_s > 0);
    blocked = edge_forward_blocked(&state);
    if (state.n_pre + state.n_at + state.n_fall != before) {
        openmbot_event_post(EV_SEV_WARNING, event == EDGE_FALL ? "edge: free fall, stopped"
            : stop ? "edge: stopped at a drop ahead" : "edge: drop ahead, forward blocked");
    }

    portENTER_CRITICAL(&lock);
    health.enabled = state.enabled;
    health.sensitivity = state.sensitivity;
    health.armed = edge_armed(&state);
    health.blocked = blocked;
    health.color_ok = in.color_valid;
    health.override_active = now_us < state.override_until_us;
    health.n_pre = state.n_pre;
    health.n_at = state.n_at;
    health.n_fall = state.n_fall;
    health.last_event = (uint8_t)state.last_event;
    health.last_event_us = state.last_event_us;
    for (int i = 0; i < EDGE_SPOTS; ++i) {
        health.base[i] = state.base_valid[i] ? (uint8_t)(state.base[i] + 0.5f) : 0;
    }
    portEXIT_CRITICAL(&lock);
    return stop;
}

bool openmbot_edge_filter_drive(int32_t *linear_mm_s, int32_t *angular_mrad_s) {
    if (!blocked || *linear_mm_s <= 0) {
        return true;
    }
    *linear_mm_s = 0;
    return *angular_mrad_s != 0;
}

bool openmbot_edge_blocked(void) {
    return blocked;
}

void openmbot_edge_set_policy(bool enabled, uint8_t sensitivity) {
    portENTER_CRITICAL(&lock);
    cfg_enabled = enabled;
    cfg_sensitivity = sensitivity > EDGE_SENS_HIGH ? EDGE_SENS_NORMAL : sensitivity;
    portEXIT_CRITICAL(&lock);
}

void openmbot_edge_override(uint32_t ms) {
    const int64_t until = esp_timer_get_time() + (int64_t)(ms > MAX_OVERRIDE_MS ? MAX_OVERRIDE_MS : ms) * 1000;
    portENTER_CRITICAL(&lock);
    cfg_override_until_us = until;
    portEXIT_CRITICAL(&lock);
}

void openmbot_edge_health(openmbot_edge_health_t *out) {
    portENTER_CRITICAL(&lock);
    *out = health;
    out->enabled = cfg_enabled;
    out->sensitivity = cfg_sensitivity;
    portEXIT_CRITICAL(&lock);
}
