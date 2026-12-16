/* SPDX-License-Identifier: MIT */
// Passive IMU contact detector, see contact_logic.h and docs/CONTACT.md.
#include "contact_logic.h"

#include <string.h>

#define VIB_TAU_S 1.0f              // running travel-axis vibration level (mean absolute residual)
#define VIB_TO_SIGMA 1.25f
#define A_FILTER 0.5f               // one-pole on the travel-axis deceleration: ~2 samples
#define A_MAX_THRESHOLD 3.0f        // the vibration-derived threshold never rises above this (rough floor keeps a detector)
#define V_LAG_TAU_S 0.15f           // wheel speed "before the pulse"
#define AZ_REF_TAU_S 0.5f
#define AZ_LP_TAU_S 0.05f
#define AZ_CLAMP 6.0f
#define GZ_REF_TAU_S 0.5f
#define UP_REF_TAU_S 3.0f
#define PULSE_END_FRACTION 0.4f     // the pulse is over when the filtered deceleration stays below this fraction of the threshold
#define PULSE_END_SAMPLES 4
#define ONSET_FRACTION 0.3f
#define ONSET_MAX_BACK 12
#define CMD_TICK_S 0.05f
#define MAX_GAP_S 0.05f

static float absf(float x) {
    return x < 0.0f ? -x : x;
}

// One-pole gain for a step of dt: computed only when the sample period changes (at 200 Hz it never does), so the tick has no divide.
static void refresh_gains(contact_t *c, float dt) {
    c->dt_s = dt;
    c->inv_dt = 1.0f / dt;
    c->k_vib = dt / (VIB_TAU_S + dt);
    c->k_vlag = dt / (V_LAG_TAU_S + dt);
    c->k_azref = dt / (AZ_REF_TAU_S + dt);
    c->k_azlp = dt / (AZ_LP_TAU_S + dt);
    c->k_gzref = dt / (GZ_REF_TAU_S + dt);
    c->k_upref = dt / (UP_REF_TAU_S + dt);
}

static float lpk(float state, float x, float k) {
    return state + (x - state) * k;
}

void contact_reset(contact_t *c) {
    memset(c, 0, sizeof(*c));
    c->confirm_s = CONTACT_CONFIRM_S;
    c->sat_ms2 = CONTACT_SAT_MS2;
}

void contact_set_range(contact_t *c, float full_scale_ms2) {
    c->sat_ms2 = 0.92f * full_scale_ms2;
}

// Largest command reduction (m/s) toward the travel direction within the command window.
static float command_reduction(const contact_t *c, float now_v) {
    float peak = c->dir_sign * now_v;
    for (int i = 0; i < 10; ++i) {
        const float v = c->dir_sign * c->cmd_hist[i];
        peak = v > peak ? v : peak;
    }
    return peak - c->dir_sign * now_v;
}

static contact_sonar_t sonar_state(const contact_t *c, const contact_in_t *in, float *range) {
    *range = in->sonar_m;
    if (c->dir_sign < 0) {
        return CONTACT_SONAR_NA;
    }
    if (!(in->sonar_m > 0.0f && in->sonar_m <= CONTACT_SONAR_MAX_M)) {  // also NaN: the simulator reports no echo that way
        return CONTACT_SONAR_ABSENT;
    }
    if (!(in->sonar_age_s <= CONTACT_SONAR_STALE_S)) {
        return CONTACT_SONAR_STALE;
    }
    return in->sonar_m <= CONTACT_SONAR_NEAR_M ? CONTACT_SONAR_NEAR : CONTACT_SONAR_FAR;
}

static void end_pulse(contact_t *c, int reason) {
    if (c->pulsing && reason >= 0) {
        c->stats.rejected[reason]++;
    }
    c->pulsing = false;
    c->below = 0;
    c->hi = 0;
}

bool contact_step(contact_t *c, const contact_in_t *in, contact_event_t *out) {
    const float dt = (float)(in->t_us - c->last_us) * 1e-6f;
    const bool first = c->last_us == 0;
    c->last_us = in->t_us;
    if (first || dt <= 0.0f || dt > MAX_GAP_S) {
        c->filled = 0;
        c->pulsing = false;
        c->below = 0;
        return false;
    }
    if (absf(dt - c->dt_s) > 1e-6f) {
        refresh_gains(c, dt);
    }

    // ---- lift / tilt: slow gravity reference and the sustained vertical acceleration
    bool lift = false;
    if (in->up_valid) {
        if (!c->have_ref) {
            c->up_ref[0] = in->up_x; c->up_ref[1] = in->up_y; c->up_ref[2] = in->up_z;
            c->have_ref = true;
        }
        float dot = in->up_x * c->up_ref[0] + in->up_y * c->up_ref[1] + in->up_z * c->up_ref[2];
        dot = dot > 1.0f ? 1.0f : dot;
        // 1 - cos(tilt), compared without trigonometry on the hot path
        const float lim = CONTACT_LIFT_TILT_1MCOS;
        // The attitude filter can swing for a window or two when a hit lands in it: only a tilt that persists is a lift.
        c->tilt_s = (1.0f - dot) > lim ? c->tilt_s + dt : 0.0f;
        lift = c->tilt_s >= CONTACT_LIFT_TILT_S;
        c->up_ref[0] = lpk(c->up_ref[0], in->up_x, c->k_upref);
        c->up_ref[1] = lpk(c->up_ref[1], in->up_y, c->k_upref);
        c->up_ref[2] = lpk(c->up_ref[2], in->up_z, c->k_upref);
    }
    // Clamped: one huge vertical sample (a bounce, an aliased spike) must not look like a sustained lift.
    c->az_lp = lpk(c->az_lp, in->az > AZ_CLAMP ? AZ_CLAMP : (in->az < -AZ_CLAMP ? -AZ_CLAMP : in->az), c->k_azlp);
    if (lift) {
        c->lift_until_us = in->t_us + (int64_t)(CONTACT_LIFT_HOLD_S * 1e6f);
    }
    if (absf(c->az_lp) > CONTACT_LIFT_AZ) {  // a bounce or drop is over faster than a pickup: shorter hold
        const int64_t until = in->t_us + (int64_t)(CONTACT_LIFT_AZ_HOLD_S * 1e6f);
        c->lift_until_us = until > c->lift_until_us ? until : c->lift_until_us;
    }
    const bool lifted = in->t_us < c->lift_until_us;
    if (lifted) {
        c->lift_last_us = in->t_us;
    }
    if (in->clipped || (c->dir_sign && -(float)c->dir_sign * in->ax >= c->sat_ms2)) {
        c->clip_until_us = in->t_us + 300000;  // a pulse lasts at most CONTACT_PULSE_MAX_S
    }

    // ---- travel direction (latched while a pulse runs: the wheels stall during the contact)
    if (!c->pulsing) {
        const float v = in->wheel_fresh ? in->wheel_v_mps : 0.0f;
        c->dir_sign = absf(v) >= CONTACT_V_MIN_MPS ? (v > 0.0f ? 1 : -1) : 0;
    }
    const float a_d = c->dir_sign ? -(float)c->dir_sign * in->ax : 0.0f;

    // ---- slow references (not while a pulse is running)
    const float gz_res = in->gz_rps - (in->wheel_fresh ? in->wheel_w_rps : 0.0f);
    if (!c->pulsing) {
        c->gz_ref = lpk(c->gz_ref, gz_res, c->k_gzref);
        c->v_lag = lpk(c->v_lag, in->wheel_fresh ? absf(in->wheel_v_mps) : 0.0f, c->k_vlag);
        c->az_ref = lpk(c->az_ref, in->az, c->k_azref);
    }
    const float az_dev = in->az - c->az_ref;

    // ---- command history, one entry per 50 ms
    c->cmd_tick_s += dt;
    if (c->cmd_tick_s >= CMD_TICK_S) {
        c->cmd_tick_s = 0.0f;
        c->cmd_head = (uint8_t)((c->cmd_head + 1) % 10);
        c->cmd_hist[c->cmd_head] = in->cmd_v_mps;
    }

    // ---- filtered pulse signal, vibration level and the ring
    const float prev_f = c->a_f;
    c->a_f += (a_d - c->a_f) * A_FILTER;
    if (!c->pulsing && c->dir_sign) {
        c->vib = lpk(c->vib, absf(a_d - c->a_f), c->k_vib);
    }
    float thr = CONTACT_VIB_K * VIB_TO_SIGMA * c->vib;
    thr = thr < CONTACT_A_MIN ? CONTACT_A_MIN : (thr > A_MAX_THRESHOLD ? A_MAX_THRESHOLD : thr);

    c->head = (uint8_t)((c->head + 1) % CONTACT_RING);
    c->ring_ad[c->head] = a_d;
    c->ring_az[c->head] = az_dev;
    c->ring_gz[c->head] = gz_res - c->gz_ref;
    c->ring_t[c->head] = in->t_us;
    if (c->filled < CONTACT_RING) {
        c->filled++;
    }

    if (c->pending) {
        if (lifted) {
            c->pending = false;
            c->stats.rejected[CONTACT_REJ_LIFT]++;
            c->refractory_until_us = 0;
        } else if (in->t_us >= c->pending_due_us) {
            c->pending = false;
            c->pending_event.detect_us = in->t_us;
            c->stats.events++;
            c->stats.last = c->pending_event;
            if (out) {
                *out = c->pending_event;
            }
            return true;
        }
    }
    if (lifted) {
        end_pulse(c, c->pulsing ? CONTACT_REJ_LIFT : -1);
        return false;
    }
    if (in->t_us < c->refractory_until_us) {
        return false;
    }

    // ---- pulse start
    if (!c->pulsing) {
        if (c->dir_sign == 0 || c->a_f < thr) {
            return false;
        }
        c->pulsing = true;
        c->thr = thr;
        c->speed0 = c->v_lag;
        c->dv = c->peak = c->peak_vert = c->jerk = 0.0f;
        c->yaw_min = c->yaw_max = 0.0f;
        c->below = 0;
        c->hi = 0;
        // Walk back to where the deceleration rose above a fraction of the threshold.
        int back = 0;
        while (back < ONSET_MAX_BACK && back + 1 < c->filled
            && c->ring_ad[(c->head + CONTACT_RING - back - 1) % CONTACT_RING] >= ONSET_FRACTION * thr) {
            ++back;
        }
        c->onset_us = c->ring_t[(c->head + CONTACT_RING - back) % CONTACT_RING];
        for (int k = back; k >= 0; --k) {
            const int i = (c->head + CONTACT_RING - k) % CONTACT_RING;
            const int p = (i + CONTACT_RING - 1) % CONTACT_RING;
            const float step = k == back ? dt : (float)(c->ring_t[i] - c->ring_t[p]) * 1e-6f;
            c->dv += c->ring_ad[i] * step * (c->ring_ad[i] >= c->sat_ms2 ? CONTACT_SAT_WEIGHT : 1.0f);
            c->peak_vert = absf(c->ring_az[i]) > c->peak_vert ? absf(c->ring_az[i]) : c->peak_vert;
            c->yaw_min = c->ring_gz[i] < c->yaw_min ? c->ring_gz[i] : c->yaw_min;
            c->yaw_max = c->ring_gz[i] > c->yaw_max ? c->ring_gz[i] : c->yaw_max;
        }
        c->peak = c->a_f;
        c->prev_f = prev_f;
    } else {
        c->dv += a_d * dt * (a_d >= c->sat_ms2 ? CONTACT_SAT_WEIGHT : 1.0f);
        c->peak_vert = absf(az_dev) > c->peak_vert ? absf(az_dev) : c->peak_vert;
        const float yaw = gz_res - c->gz_ref;
        c->yaw_min = yaw < c->yaw_min ? yaw : c->yaw_min;
        c->yaw_max = yaw > c->yaw_max ? yaw : c->yaw_max;
    }
    if (c->a_f > c->peak) {
        c->peak = c->a_f;
    }
    const float rise = (c->a_f - prev_f) * c->inv_dt;
    if (rise > c->jerk) {
        c->jerk = rise;
    }
    if (c->a_f >= c->thr) {
        c->hi++;
        c->below = 0;
    } else if (c->a_f < PULSE_END_FRACTION * c->thr) {
        c->below++;
    } else {
        c->below = 0;
    }

    const float elapsed = (float)(in->t_us - c->onset_us) * 1e-6f;
    const float red = command_reduction(c, in->cmd_v_mps);
    float need = CONTACT_DV_REL * c->speed0;
    need = need < CONTACT_DV_ABS ? CONTACT_DV_ABS : need;
    need += CONTACT_EXPLAIN_GAIN * red;

    if (c->hi >= CONTACT_PERSIST && c->dv >= need) {
        // The command still drives on (it was not taken away) and the pulse is not vertical.
        if (c->peak_vert > CONTACT_VERTICAL_RATIO * c->peak) {
            end_pulse(c, CONTACT_REJ_VERTICAL);
            return false;
        }
        contact_event_t e = {0};
        e.onset_us = c->onset_us;
        e.detect_us = in->t_us;
        e.peak_decel = c->peak;
        e.jerk = c->jerk;
        e.dv = c->dv;
        e.speed_mps = c->speed0;
        const float kick = c->yaw_max > -c->yaw_min ? c->yaw_max : c->yaw_min;
        e.yaw_kick_rps = kick;
        const bool side = absf(kick) >= CONTACT_YAW_KICK_RPS;
        const bool left = (c->dir_sign > 0) == (kick > 0.0f);
        e.dir = c->dir_sign > 0 ? (side ? (left ? CONTACT_DIR_FRONT_LEFT : CONTACT_DIR_FRONT_RIGHT) : CONTACT_DIR_FRONT)
                                : (side ? (left ? CONTACT_DIR_REAR_LEFT : CONTACT_DIR_REAR_RIGHT) : CONTACT_DIR_REAR);
        e.sonar = sonar_state(c, in, &e.sonar_m);
        e.flags = (in->t_us < c->clip_until_us ? CONTACT_FLAG_CLIPPED : 0u)
            | (c->lift_last_us != 0 && in->t_us - c->lift_last_us < 1000000 ? CONTACT_FLAG_AFTER_LIFT : 0u);
        const float strength = (c->peak / c->thr - 1.0f) * 0.5f;
        const float slim = 1.0f - c->peak_vert / (CONTACT_VERTICAL_RATIO * c->peak);
        e.confidence = 0.45f + 0.25f * (strength > 1.0f ? 1.0f : strength)
            + 0.15f * (c->dv / (2.0f * need) > 1.0f ? 1.0f : c->dv / (2.0f * need)) + 0.15f * (slim < 0.0f ? 0.0f : slim);
        c->refractory_until_us = in->t_us + (int64_t)(CONTACT_REFRACTORY_S * 1e6f);
        end_pulse(c, -1);
        if (c->confirm_s > 0.0f) {
            c->pending = true;
            c->pending_event = e;
            c->pending_due_us = in->t_us + (int64_t)(c->confirm_s * 1e6f);
            return false;
        }
        c->stats.events++;
        c->stats.last = e;
        if (out) {
            *out = e;
        }
        return true;
    }
    if (c->below >= PULSE_END_SAMPLES || elapsed > CONTACT_PULSE_MAX_S) {
        end_pulse(c, red > CONTACT_DV_ABS ? CONTACT_REJ_COMMAND : CONTACT_REJ_DV);
    }
    return false;
}
