/* SPDX-License-Identifier: MIT */

#include <math.h>
#include <string.h>

#include "edge_logic.h"
#include "edge_fp32.h"

#define DEG (0.017453292f)

// Per sensitivity (low, normal, high).
static const float NOSURF_ABS[3] = {2.0f, 3.0f, 5.0f};        // "no surface" level (counts of 0..127)
static const float CONFIRM_S[3] = {0.060f, 0.030f, 0.015f};   // spot must stay lost this long
static const float PITCH_DEV_DEG[3] = {8.0f, 6.0f, 4.5f};     // nose-down against the baseline
static const float PITCH_RATE_DPS[3] = {70.0f, 50.0f, 35.0f}; // reached this fast (peak in the last 0.3 s)
static const float PITCH_CONFIRM_S[3] = {0.100f, 0.070f, 0.050f};  // and held this long (a bump comes back)
static const float FALL_G[3] = {0.30f, 0.40f, 0.50f};
static const float FALL_S[3] = {0.080f, 0.060f, 0.040f};

#define BASE_MIN 16.0f            // a spot without a floor baseline above this is not evidence
#define NOSURF_REL 0.125f         // and the level must be below 1/8 of the baseline
#define DARK_FRAC 0.30f           // high sensitivity: a persistent dark patch (below 30 %) also counts
#define DARK_CONFIRM_M 0.05f      // after this much forward travel
#define BASE_TAU_S 1.0f
#define BASE_TAU_DARK_S 4.0f
#define PITCH_TAU_S 2.0f
#define PITCH_QUIET_RPS (15.0f * DEG)
#define RATE_HOLD_US 300000
#define BACKOFF_M 0.05f           // reverse travel that clears the latch
#define CALM_CLEAR_S 2.0f
#define MAX_DT_S 0.1f

void edge_reset(edge_t *e) {
    const bool enabled = e->enabled;
    const uint8_t sensitivity = e->sensitivity;
    memset(e, 0, sizeof(*e));
    e->enabled = enabled;
    e->sensitivity = sensitivity > EDGE_SENS_HIGH ? EDGE_SENS_NORMAL : sensitivity;
}

void edge_set_policy(edge_t *e, bool enabled, uint8_t sensitivity) {
    e->enabled = enabled;
    e->sensitivity = sensitivity > EDGE_SENS_HIGH ? EDGE_SENS_NORMAL : sensitivity;
    if (!enabled) {
        e->latch = EDGE_CAUSE_NONE;
    }
}

void edge_override(edge_t *e, int64_t until_us) {
    e->override_until_us = until_us;
    if (e->latch == EDGE_CAUSE_PRE) {
        e->latch = EDGE_CAUSE_NONE;
    }
}

bool edge_forward_blocked(const edge_t *e) {
    return e->enabled && e->latch != EDGE_CAUSE_NONE;
}

bool edge_armed(const edge_t *e) {
    for (int i = 0; i < EDGE_SPOTS; ++i) {
        if (e->base_valid[i] && e->base[i] >= BASE_MIN) {
            return true;
        }
    }
    return false;
}

static edge_event_t fire(edge_t *e, edge_event_t event, int64_t now_us) {
    e->latch = event == EDGE_PRE ? EDGE_CAUSE_PRE : EDGE_CAUSE_POSE;
    e->back_m = 0.0f;
    e->calm_s = 0.0f;
    e->last_event = event;
    e->last_event_us = now_us;
    e->low_s[0] = e->low_s[1] = e->low_s[2] = e->low_s[3] = 0.0f;
    e->fall_s = e->dip_s = 0.0f;
    if (event == EDGE_PRE) {
        ++e->n_pre;
    } else if (event == EDGE_AT) {
        ++e->n_at;
    } else {
        ++e->n_fall;
    }
    return event;
}

edge_event_t edge_step(edge_t *e, const edge_in_t *in) {
    if (!e->enabled) {
        e->last_us = in->now_us;
        return EDGE_NONE;
    }
    float dt = e->last_us != 0 ? (float)(in->now_us - e->last_us) * 1e-6f : 0.0f;
    e->last_us = in->now_us;
    if (!(dt > 0.0f)) {
        return EDGE_NONE;
    }
    if (dt > MAX_DT_S) {
        dt = MAX_DT_S;
    }
    const unsigned s = e->sensitivity;
    const float v = in->v_valid ? in->v_mps : 0.0f;
    const bool moving = in->driving || fabsf(v) > 0.02f;
    const bool forward = in->driving ? in->cmd_linear_mps > 0.0f : v > 0.02f;

    // Reverse travel since the latch (the back-off that clears it).
    if (e->latch != EDGE_CAUSE_NONE && v < 0.0f) {
        e->back_m += -v * dt;
    }

    // ---- free fall ----
    edge_event_t event = EDGE_NONE;
    if (in->accel_valid && in->accel_g > 0.01f && in->accel_g < FALL_G[s]) {
        e->fall_s += dt;
        if (e->fall_s >= FALL_S[s] && moving) {
            event = EDGE_FALL;
        }
    } else {
        e->fall_s = 0.0f;
    }

    // ---- nose dip of the 6D pose ----
    if (in->pose_valid) {
        if (!e->pitch_init) {
            e->pitch_base = in->pitch_rad;
            e->pitch_init = true;
            e->rate_hold = 0.0f;
        }
        if (in->pitch_rate_rps < e->rate_hold || in->now_us > e->rate_hold_until_us) {
            e->rate_hold = in->pitch_rate_rps;
            e->rate_hold_until_us = in->now_us + RATE_HOLD_US;
        }
        const float dev = in->pitch_rad - e->pitch_base;
        if (dev <= -PITCH_DEV_DEG[s] * DEG && e->rate_hold <= -PITCH_RATE_DPS[s] * DEG) {
            e->dip_s += dt;
            if (event == EDGE_NONE && moving && e->dip_s >= PITCH_CONFIRM_S[s]) {
                event = EDGE_AT;
            }
        } else {
            e->dip_s = 0.0f;
        }
        if (fabsf(in->pitch_rate_rps) < PITCH_QUIET_RPS) {  // slow baseline: follows ramps, not dips
            e->pitch_base += (in->pitch_rad - e->pitch_base) * fminf(1.0f, dt / PITCH_TAU_S);
        }
    } else {
        e->pitch_init = false;
        e->dip_s = 0.0f;
    }

    // ---- surface lost under the colour sensor ----
    const bool override = in->now_us < e->override_until_us;
    bool all_floor = in->color_valid;
    bool pre = false;
    float rels[EDGE_SPOTS] = {1.0f, 1.0f, 1.0f, 1.0f};
    float min_lv = 127.0f;
    float max_rel = 0.0f;
    float min_rel = 1.5f;
    float max_low_s = 0.0f;
    float max_dark_m = 0.0f;
    int n_lost = 0;
    bool hard_pre = false;
    bool soft_pre = false;
    for (int i = 0; i < EDGE_SPOTS; ++i) {
        if (!in->color_valid) {
            e->low_s[i] = 0.0f;
            e->dark_m[i] = 0.0f;
            continue;
        }
        const float level = (float)(in->color[i] & 0x7F);
        const bool armed = e->base_valid[i] && e->base[i] >= BASE_MIN;
        const float base_den = armed ? e->base[i] : 70.0f;
        const float rel = fminf(1.5f, level / base_den);
        rels[i] = rel;
        if (level < min_lv) {
            min_lv = level;
        }
        if (rel > max_rel) {
            max_rel = rel;
        }
        if (rel < min_rel) {
            min_rel = rel;
        }
        const bool lost = armed && level <= NOSURF_ABS[s] && level <= e->base[i] * NOSURF_REL;
        const bool hard_void = armed && level <= 2.0f && level <= e->base[i] * NOSURF_REL;
        const bool dark = armed && !lost && s == EDGE_SENS_HIGH && level < e->base[i] * DARK_FRAC;
        if (armed && level < e->base[i] * 0.5f) {
            all_floor = false;
        }
        if (lost) {
            ++n_lost;
            e->low_s[i] += dt;
            if (e->low_s[i] >= CONFIRM_S[s] && !override) {
                if (hard_void || s != EDGE_SENS_HIGH) {
                    hard_pre = true;
                } else {
                    soft_pre = true;
                }
            }
        } else {
            e->low_s[i] = 0.0f;
        }
        if (dark && forward) {
            e->dark_m[i] += v * dt;
            if (e->dark_m[i] >= DARK_CONFIRM_M && !override) {
                soft_pre = true;
            }
        } else if (!dark) {
            e->dark_m[i] = 0.0f;
        }
        if (e->low_s[i] > max_low_s) {
            max_low_s = e->low_s[i];
        }
        if (e->dark_m[i] > max_dark_m) {
            max_dark_m = e->dark_m[i];
        }
        // Baseline of the floor: only from a surface (not from "no surface"), slower when darker.
        if (level > NOSURF_ABS[s] || !e->base_valid[i]) {
            if (!e->base_valid[i]) {
                if (level >= BASE_MIN) {
                    e->base[i] = level;
                    e->base_valid[i] = true;
                }
            } else {
                const float tau = level < e->base[i] * DARK_FRAC ? BASE_TAU_DARK_S : BASE_TAU_S;
                e->base[i] += (level - e->base[i]) * fminf(1.0f, dt / tau);
            }
        }
    }
    // Distilled asymmetric-loss FP32 cliff vs dark-carpet discriminator (416 B .rodata, 0 B static DRAM).
    const float dev_deg = (in->pose_valid && e->pitch_init) ? ((in->pitch_rad - e->pitch_base) / DEG) : 0.0f;
    const float rate_dps = (in->pose_valid && e->pitch_init) ? (e->rate_hold / DEG) : 0.0f;
    const float acc_g = in->accel_valid ? in->accel_g : 1.0f;
    const float fx[EDGE_FP32_IN] = {
        rels[0], rels[1], rels[2], rels[3],
        fminf(1.5f, min_lv / 32.0f),
        0.25f * (rels[0] + rels[1] + rels[2] + rels[3]),
        in->color_valid ? fmaxf(0.0f, max_rel - min_rel) : 0.0f,
        (float)n_lost * 0.25f,
        fminf(1.5f, max_low_s / 0.08f),
        fminf(1.5f, max_dark_m / 0.10f),
        fmaxf(-1.0f, fminf(1.5f, -dev_deg / 10.0f)),
        fmaxf(-1.0f, fminf(1.5f, -rate_dps / 80.0f)),
        fmaxf(-0.5f, fminf(1.5f, (1.0f - acc_g) / 0.70f)),
        fmaxf(-1.0f, fminf(1.0f, v / 0.35f)),
    };
    e->fp32_cliff_prob = edge_fp32_cliff_prob(fx);
    pre = hard_pre;
#ifdef EDGE_DISABLE_FP32
    if (soft_pre) {
        pre = true;
    }
#else
    // On EDGE_SENS_HIGH ambiguous dark/marginal bands (3..5 counts or dark patches), gate with FP32!
    if (soft_pre && e->fp32_cliff_prob >= 0.55f) {
        pre = true;
    }
#endif
    if (event == EDGE_NONE && pre) {
        event = EDGE_PRE;
    }

    // ---- latch ----
    if (event != EDGE_NONE) {
        if (e->latch == EDGE_CAUSE_NONE) {
            return fire(e, event, in->now_us);
        }
        // Already latched: report the evidence again (the caller stops a moving robot) but count nothing.
        e->last_event_us = in->now_us;
        return event;
    }
    if (e->latch != EDGE_CAUSE_NONE) {
        const bool floor_visible = in->color_valid && all_floor;
        e->calm_s = (!moving && floor_visible) ? e->calm_s + dt : 0.0f;
        if (e->back_m >= BACKOFF_M && !(in->color_valid && !all_floor)) {
            e->latch = EDGE_CAUSE_NONE;
        } else if (e->latch == EDGE_CAUSE_PRE && e->calm_s >= CALM_CLEAR_S) {
            e->latch = EDGE_CAUSE_NONE;
        }
    }
    return EDGE_NONE;
}
