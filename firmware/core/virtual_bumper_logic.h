/* SPDX-License-Identifier: MIT */
/* Pure portable C99 virtual bumper state machine and 8-event ring buffer.
 *
 * Zero ESP-IDF dependencies: compiles directly on host cc and xtensa-esp32-elf-gcc
 * (-std=c99 -Wall -Wextra -Werror). Strictly advisory sensing — never commands motion.
 */
#ifndef OPENMBOT_VIRTUAL_BUMPER_LOGIC_H
#define OPENMBOT_VIRTUAL_BUMPER_LOGIC_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include "impact_h0_fp32.h"

#ifdef __cplusplus
extern "C" {
#endif

#define VIRTUAL_BUMPER_EVENT_RING         8u
#define VIRTUAL_BUMPER_POST_WAIT_SAMPLES  9u    /* 45 ms @ 200 Hz causal post-trigger window */
#define VIRTUAL_BUMPER_COOLDOWN_SAMPLES   130u  /* 650 ms @ 200 Hz post-event cooldown */
#define VIRTUAL_BUMPER_REFRACTORY_SAMPLES 70u   /* 350 ms @ 200 Hz refractory debounce */

typedef struct {
    uint64_t time_us;
    uint32_t seq;
    uint8_t bumper_zone;
    uint8_t height_band;
    uint8_t slam_action;
    uint8_t top_hypothesis;
    uint8_t trigger_reason;
    uint8_t pad[3];
    float confidence;
    float contact_xyz_m[3];
    float contact_normal_xy[2];
    float impulse_6d[6];
} virtual_bumper_event_t;

typedef struct {
    impact_h0_state_t h0_state;
    impact_h0_result_t last_result; /* Kept inside state (PSRAM) to avoid large FreeRTOS stack frames */
    impact_h0_trigger_config_t trigger_cfg;
    const impact_h04_model_t *model;
    virtual_bumper_event_t ring[VIRTUAL_BUMPER_EVENT_RING];
    uint64_t pending_trigger_us;
    uint32_t seq;
    uint32_t samples;
    uint32_t triggers;
    uint32_t events;
    uint32_t static_hits;
    uint32_t external_hits;
    uint32_t ignored;
    uint16_t pending_countdown;
    uint16_t refractory_remaining;
    uint16_t cooldown_remaining;
    uint8_t pending_active;
    uint8_t pending_reason;
    uint8_t ring_count;
    uint8_t ring_head;
    uint8_t initialized;
    uint8_t pad;
} virtual_bumper_state_t;

static inline void virtual_bumper_init(
    virtual_bumper_state_t *state,
    const impact_h04_model_t *model
) {
    if (state == NULL) {
        return;
    }
    memset(state, 0, sizeof(*state));
    impact_h0_reset(&state->h0_state);
    impact_h0_default_trigger_config(&state->trigger_cfg);
    state->model = model;
    state->initialized = (model != NULL) ? 1u : 0u;
}

static inline bool virtual_bumper_latest(
    const virtual_bumper_state_t *state,
    virtual_bumper_event_t *out
) {
    if (state == NULL || out == NULL || state->ring_count == 0u) {
        return false;
    }
    *out = state->ring[state->ring_head];
    return true;
}

static inline bool virtual_bumper_ring_get(
    const virtual_bumper_state_t *state,
    uint8_t age_index,
    virtual_bumper_event_t *out
) {
    if (state == NULL || out == NULL || age_index >= state->ring_count) {
        return false;
    }
    uint8_t slot = (uint8_t)((state->ring_head + VIRTUAL_BUMPER_EVENT_RING - age_index)
                             % VIRTUAL_BUMPER_EVENT_RING);
    *out = state->ring[slot];
    return true;
}

/* Advance the virtual bumper state machine by one 200 Hz sensor frame.
 * Returns true ONLY when a new confirmed contact event is latched into the 8-event ring.
 */
static inline bool virtual_bumper_step(
    virtual_bumper_state_t *state,
    uint64_t time_us,
    const impact_h0_sample_t *sample,
    virtual_bumper_event_t *out_event_opt
) {
    if (state == NULL || state->initialized == 0u || state->model == NULL || sample == NULL) {
        return false;
    }

    state->samples++;
    if (state->refractory_remaining > 0u) {
        state->refractory_remaining--;
    }
    if (state->cooldown_remaining > 0u) {
        state->cooldown_remaining--;
    }

    impact_h0_trigger_reason_t reason = IMPACT_TRIGGER_NONE;
    bool triggered = impact_h0_check_trigger(&state->h0_state, sample, &state->trigger_cfg, &reason);
    if (reason == IMPACT_TRIGGER_INVALID) {
        state->pending_active = 0u;
        state->pending_countdown = 0u;
        state->ignored++;
        return false;
    }

    if (state->pending_active == 0u) {
        if (triggered && state->cooldown_remaining == 0u && state->h0_state.filled >= 4u) {
            state->triggers++;
            state->pending_active = 1u;
            state->pending_reason = (uint8_t)reason;
            state->pending_trigger_us = time_us;
            state->pending_countdown = VIRTUAL_BUMPER_POST_WAIT_SAMPLES;
        }
        return false;
    }

    if (state->pending_countdown > 0u) {
        state->pending_countdown--;
    }
    if (state->pending_countdown > 0u) {
        return false;
    }

    /* Causal 45 ms post-trigger window complete: evaluate full H0.4 estimator. */
    state->pending_active = 0u;
    bool ok = impact_h04_estimate(&state->h0_state, state->model, NULL, 0u, &state->last_result);
    if (!ok || !state->last_result.valid || !state->last_result.is_contact) {
        state->ignored++;
        state->cooldown_remaining = VIRTUAL_BUMPER_REFRACTORY_SAMPLES;
        return false;
    }

    if (state->refractory_remaining > 0u) {
        state->ignored++;
        state->cooldown_remaining = VIRTUAL_BUMPER_REFRACTORY_SAMPLES;
        return false;
    }

    state->cooldown_remaining = VIRTUAL_BUMPER_COOLDOWN_SAMPLES;
    state->refractory_remaining = VIRTUAL_BUMPER_REFRACTORY_SAMPLES;
    state->seq++;

    uint8_t slot = (uint8_t)(state->events % VIRTUAL_BUMPER_EVENT_RING);
    virtual_bumper_event_t *ev = &state->ring[slot];
    ev->time_us = time_us;
    ev->seq = state->seq;
    ev->bumper_zone = state->last_result.bumper_zone;
    ev->height_band = state->last_result.height_band;
    ev->slam_action = state->last_result.slam_action;
    ev->top_hypothesis = state->last_result.top_hypothesis;
    ev->trigger_reason = state->pending_reason;
    ev->pad[0] = 0u;
    ev->pad[1] = 0u;
    ev->pad[2] = 0u;
    ev->confidence = state->last_result.contact_probability;
    ev->contact_xyz_m[0] = state->last_result.contact_point_m[0];
    ev->contact_xyz_m[1] = state->last_result.contact_point_m[1];
    ev->contact_xyz_m[2] = state->last_result.contact_point_m[2];
    ev->contact_normal_xy[0] = state->last_result.contact_normal_xy[0];
    ev->contact_normal_xy[1] = state->last_result.contact_normal_xy[1];
    for (size_t i = 0; i < 6u; ++i) {
        ev->impulse_6d[i] = state->last_result.impulse_6d[i];
    }

    state->ring_head = slot;
    if (state->ring_count < VIRTUAL_BUMPER_EVENT_RING) {
        state->ring_count++;
    }
    state->events++;

    if (ev->top_hypothesis == (uint8_t)IMPACT_HYP_STATIONARY_OBSTACLE) {
        state->static_hits++;
    } else if (ev->top_hypothesis == (uint8_t)IMPACT_HYP_MOVING_EXTERNAL_OBJECT
               || ev->top_hypothesis == (uint8_t)IMPACT_HYP_SUSTAINED_EXTERNAL_PUSH) {
        state->external_hits++;
    }

    if (out_event_opt != NULL) {
        *out_event_opt = *ev;
    }
    return true;
}

#ifdef __cplusplus
}
#endif

#endif /* OPENMBOT_VIRTUAL_BUMPER_LOGIC_H */
