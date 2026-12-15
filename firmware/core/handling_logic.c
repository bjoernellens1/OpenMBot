/* SPDX-License-Identifier: MIT */
// See handling_logic.h and docs/HANDLING.md.

#include "handling_logic.h"

#include <math.h>
#include <string.h>

#define LP_TAU_S 0.6f          // gravity / slow acceleration reference for the high-pass
#define VIB_TAU_S 0.3f
#define RATE_TAU_S 0.3f
#define VERT_TAU_S 0.1f
#define VIB_CLIP_G 0.08f       // one impact must not look like a hand: clip, then take the median of 9 windows
#define RATE_CLIP_RPS 0.06f
#define SCORE_DECAY 1.5f
#define MAX_DT_S 0.25f
#define WHEEL_V_ACTIVE_MPS 0.02f
#define WHEEL_W_ACTIVE_RPS 0.1f
#define CALM_ACCEL_G 0.012f    // per window: calm enough to count towards "put down"
#define CALM_GYRO_RPS 0.012f
#define CALM_STEADY_G 0.05f    // |a| within 1 g +/- this
#define IMPACT_G 0.3f
#define REF_TAU_S 1.0f
#define REF_QUIET_S 2.0f
#define SHAKE_SPACING_S 0.5f
#define SHAKE_SPAN_S 1.0f
#define SHAKE_REFRACTORY_S 1.5f
#define TAP_MAX_SPIKE_S 0.1f
#define TAP_MIN_GAP_S 0.06f
#define TAP_MAX_GAP_S 0.4f
#define TAP_CONFIRM_S 0.25f
#define TAP_QUIET_S 0.3f
#define TAP_AFTER_HANDLING_S 1.5f
#define TW_ARM_RAD 0.2618f     // 15 degrees: the excursion starts
#define TW_BACK_RAD 0.1745f    // 10 degrees: back
#define TW_WITHIN_S 1.5f
#define TW_LATE_HANDLED_S 1.2f // a tilt that became a pick-up still counts while it is this young
#define SIGMA_XY0_M 0.08f
#define SIGMA_XY_RATE 0.5f     // m per s handled
#define SIGMA_XY_MAX_M 8.0f
#define SIGMA_YAW0_RAD 0.15f
#define SIGMA_YAW_RATE 0.35f
#define PI_F 3.14159265f

static float alpha(float dt, float tau) {
    return dt / (tau + dt);
}

static float minf(float a, float b) {
    return a < b ? a : b;
}

// Median of the last HANDLING_MEDIAN values: an impact or a ring-down is a few windows, a hand is all of them.
static float push_median(float *ring, uint8_t *pos, float value) {
    ring[*pos] = value;
    *pos = (uint8_t)((*pos + 1) % HANDLING_MEDIAN);
    float sorted[HANDLING_MEDIAN];
    for (int i = 0; i < HANDLING_MEDIAN; ++i) {
        float v = ring[i];
        int j = i;
        while (j > 0 && sorted[j - 1] > v) {
            sorted[j] = sorted[j - 1];
            --j;
        }
        sorted[j] = v;
    }
    return sorted[HANDLING_MEDIAN / 2];
}

static void unit(float *x, float *y, float *z, float fx, float fy, float fz) {
    const float n = sqrtf(fx * fx + fy * fy + fz * fz);
    if (n > 1e-6f) {
        *x = fx / n;
        *y = fy / n;
        *z = fz / n;
    } else {
        *x = *y = 0.0f;
        *z = 1.0f;
    }
}

static float angle_between(float ax, float ay, float az, float bx, float by, float bz) {
    float d = ax * bx + ay * by + az * bz;
    d = d > 1.0f ? 1.0f : (d < -1.0f ? -1.0f : d);
    return acosf(d);
}

void handling_reset(handling_t *h) {
    memset(h, 0, sizeof(*h));
    h->state = HANDLING_ON_GROUND;
    h->impact_s = 10.0f;
    h->sk_refractory_s = 0.0f;
}

void handling_relocalized(handling_t *h) {
    h->pose_unreliable = false;
}

bool handling_hold(const handling_t *h) {
    return h->state != HANDLING_ON_GROUND;
}

bool handling_handled(const handling_t *h) {
    return h->state == HANDLING_PICKED_UP || h->state == HANDLING_CARRIED;
}

const char *handling_state_name(handling_state_t state) {
    switch (state) {
    case HANDLING_PICKED_UP: return "picked_up";
    case HANDLING_CARRIED: return "carried";
    case HANDLING_PUT_DOWN: return "put_down";
    default: return "on_ground";
    }
}

static void enter(handling_t *h, handling_state_t state) {
    h->state = state;
    h->state_s = 0.0f;
}

static void update_sigma(handling_t *h) {
    h->sigma_xy_m = minf(SIGMA_XY_MAX_M, SIGMA_XY0_M + SIGMA_XY_RATE * h->handled_s);
    h->sigma_yaw_rad = minf(PI_F, SIGMA_YAW0_RAD + SIGMA_YAW_RATE * h->handled_s);
}

// Tilt-to-wake: the up vector leaves the ground reference by > 30 degrees and comes back within 1.5 s.
static uint32_t tilt_wake(handling_t *h, float dt, bool gate) {
    if (!gate) {
        if (h->tw_phase == 1) {
            h->tw_phase = 2;
        }
    }
    switch (h->tw_phase) {
    case 0:
        if (gate && h->state == HANDLING_ON_GROUND && h->tilt_rad > TW_ARM_RAD) {
            h->tw_phase = 1;
            h->tw_s = 0.0f;
            h->tw_peak = false;
        }
        break;
    case 1:
        h->tw_s += dt;
        if (h->tilt_rad > HANDLING_TILT_WAKE_RAD) {
            h->tw_peak = true;
        }
        if (h->state == HANDLING_CARRIED || h->state == HANDLING_PUT_DOWN
                || (h->state == HANDLING_PICKED_UP && h->handled_s > TW_LATE_HANDLED_S)) {
            h->tw_phase = 2;
        } else if (h->tilt_rad < TW_BACK_RAD) {
            h->tw_phase = 0;
            if (h->tw_peak && h->tw_s <= TW_WITHIN_S) {
                ++h->tilt_wakes;
                return HANDLING_EV_TILT_WAKE;
            }
        } else if (h->tw_s > TW_WITHIN_S) {
            h->tw_phase = 2;
        }
        break;
    default:  // too slow or aborted: wait for the robot to be level again
        if (h->tilt_rad < TW_BACK_RAD) {
            h->tw_phase = 0;
        }
        break;
    }
    return 0;
}

// Shake: >= 3 alternating strong accelerations on one axis, each at most 0.5 s after the previous, within 1 s.
static uint32_t shake(handling_t *h, float dt, bool gate, const float hp[3]) {
    if (h->sk_refractory_s > 0.0f) {
        h->sk_refractory_s -= dt;
    }
    for (int i = 0; i < 3; ++i) {
        if (h->sk_n[i] > 0 && h->t_s - h->sk_last[i] > SHAKE_SPACING_S) {
            h->sk_n[i] = 0;
            h->sk_sign[i] = 0;
        }
        const int8_t s = hp[i] > HANDLING_SHAKE_G ? 1 : (hp[i] < -HANDLING_SHAKE_G ? -1 : 0);
        if (!gate || s == 0 || s == h->sk_sign[i]) {
            if (s != 0 && s == h->sk_sign[i]) {
                h->sk_last[i] = h->t_s;  // still the same peak: keep the chain alive
            }
            continue;
        }
        h->sk_sign[i] = s;
        if (h->sk_n[i] == 0 || h->t_s - h->sk_first[i] > SHAKE_SPAN_S) {
            h->sk_n[i] = 1;
            h->sk_first[i] = h->t_s;
        } else {
            ++h->sk_n[i];
        }
        h->sk_last[i] = h->t_s;
        if (h->sk_n[i] >= 3 && h->sk_refractory_s <= 0.0f) {
            h->sk_refractory_s = SHAKE_REFRACTORY_S;
            memset(h->sk_n, 0, sizeof(h->sk_n));
            memset(h->sk_sign, 0, sizeof(h->sk_sign));
            ++h->shakes;
            return HANDLING_EV_SHAKE;
        }
    }
    return 0;
}

// Double tap on the shell: two sharp (< 0.1 s) impulses 0.06 .. 0.4 s apart on a robot that was at rest,
// and no third one within 0.25 s (knocking or a drum roll is not a gesture).
static uint32_t tap2(handling_t *h, float dt, bool gate, float spike) {
    const float now = h->t_s;
    uint32_t event = 0;
    if (!gate) {
        h->tap_open = false;
        h->tap_n = 0;
        h->tap_prev = spike;
        return 0;
    }
    if (h->tap_n == 2 && now - h->tap_since_s > TAP_CONFIRM_S) {
        h->tap_n = 0;
        ++h->taps;
        event = HANDLING_EV_TAP2;
    } else if (h->tap_n == 1 && now - h->tap_first_s > TAP_MAX_GAP_S + TAP_MAX_SPIKE_S) {
        h->tap_n = 0;
    }
    if (!h->tap_open && spike > HANDLING_TAP_G && h->tap_prev <= HANDLING_TAP_G) {
        h->tap_open = true;
        h->tap_dur_s = 0.0f;
        h->tap_valid = h->tap_n > 0 || h->quiet_s >= TAP_QUIET_S;
        h->tap_edge_s = now;  // rising edge time
    }
    if (h->tap_open) {
        if (spike > HANDLING_TAP_G * 0.5f) {
            h->tap_dur_s += dt;
        }
        if (h->tap_dur_s > TAP_MAX_SPIKE_S) {  // a push, not a tap
            h->tap_open = false;
            h->tap_n = 0;
        } else if (spike <= HANDLING_TAP_G * 0.5f) {
            h->tap_open = false;
            if (h->tap_valid) {
                const float edge = h->tap_edge_s;
                if (h->tap_n == 0) {
                    h->tap_n = 1;
                    h->tap_first_s = edge;
                } else if (h->tap_n == 1) {
                    const float gap = edge - h->tap_first_s;
                    if (gap >= TAP_MIN_GAP_S && gap <= TAP_MAX_GAP_S) {
                        h->tap_n = 2;
                        h->tap_since_s = edge;
                    } else if (gap > TAP_MAX_GAP_S) {
                        h->tap_first_s = edge;
                    }
                } else {  // a third impulse: not a double tap
                    h->tap_n = 0;
                }
            }
        }
    }
    h->tap_prev = spike;
    return event;
}

uint32_t handling_step(handling_t *h, const handling_in_t *in) {
    h->events = 0;
    const float dt = in->dt_s;
    if (!in->accel_ok || !(dt > 0.0f) || dt > MAX_DT_S) {
        h->primed = false;
        return 0;
    }
    const float ax = in->ax_g, ay = in->ay_g, az = in->az_g;
    const float mag = sqrtf(ax * ax + ay * ay + az * az);
    if (!h->primed) {
        h->lp_x = h->pa_x = ax;
        h->lp_y = h->pa_y = ay;
        h->lp_z = h->pa_z = az;
        h->primed = true;
        if (h->ref_x == 0.0f && h->ref_y == 0.0f && h->ref_z == 0.0f) {
            unit(&h->ref_x, &h->ref_y, &h->ref_z, ax, ay, az);
        }
        return 0;
    }
    h->t_s += dt;
    h->state_s += dt;

    // Up vector: the fused one, else the slow accelerometer mean.
    float ux, uy, uz;
    if (in->up_ok) {
        unit(&ux, &uy, &uz, in->ux, in->uy, in->uz);
    } else {
        unit(&ux, &uy, &uz, h->lp_x, h->lp_y, h->lp_z);
    }
    h->up_x = ux;
    h->up_y = uy;
    h->up_z = uz;

    // Features.
    const float hp[3] = {ax - h->lp_x, ay - h->lp_y, az - h->lp_z};
    const float hp_mag = sqrtf(hp[0] * hp[0] + hp[1] * hp[1] + hp[2] * hp[2]);
    const float a_lp = alpha(dt, LP_TAU_S);
    h->lp_x += a_lp * hp[0];
    h->lp_y += a_lp * hp[1];
    h->lp_z += a_lp * hp[2];
    // Fast jitter: the window-to-window change of the specific force (a tremor of any phase shows, a steady tilt,
    // a lifting push or a slow gravity change do not, and it needs no settling time after a move).
    const float dx = ax - h->pa_x, dy = ay - h->pa_y, dz = az - h->pa_z;
    const float jit = sqrtf(dx * dx + dy * dy + dz * dz);
    h->pa_x = ax;
    h->pa_y = ay;
    h->pa_z = az;
    h->vib2 += alpha(dt, VIB_TAU_S) * (push_median(h->med_a, &h->med_pos_a, minf(jit, VIB_CLIP_G)) - h->vib2);
    const float vib = h->vib2;  // (the name is historical: this is the filtered median magnitude, g)
    float gm = 0.0f;
    if (in->gyro_ok) {
        gm = sqrtf(in->gx_rps * in->gx_rps + in->gy_rps * in->gy_rps + in->gz_rps * in->gz_rps);
    }
    h->rate += alpha(dt, RATE_TAU_S) * (push_median(h->med_g, &h->med_pos_g, minf(gm, RATE_CLIP_RPS)) - h->rate);
    const float vertical = ax * ux + ay * uy + az * uz - 1.0f;
    h->vert += alpha(dt, VERT_TAU_S) * (vertical - h->vert);
    h->vib_g = vib;
    h->rate_rps = h->rate;
    h->vert_g = h->vert;
    h->tilt_rad = angle_between(ux, uy, uz, h->ref_x, h->ref_y, h->ref_z);

    // The wheels run on the ground: their vibration is the robot's own. Not while stuck-detect says they spin free.
    const bool wheels_active = !in->wheels_free && (in->driving
        || (in->wheel_ok && (fabsf(in->wheel_v_mps) > WHEEL_V_ACTIVE_MPS || fabsf(in->wheel_w_rps) > WHEEL_W_ACTIVE_RPS)));

    // Pick-up evidence: hand tremor (accelerometer AND gyro), a smooth vertical push, a large tilt from the ground
    // reference. While the wheels run the robot's own vibration looks like a hand: the tremor is not evidence then
    // (feat/stuck-detect stops the wheels of a robot lifted while driving; this takes over once they stand).
    const bool e_tremor = !wheels_active && vib > HANDLING_VIB_ON_G && h->rate > HANDLING_RATE_ON_RPS;
    const bool e_vert = fabsf(h->vert) > HANDLING_VERT_G * (wheels_active ? 2.0f : 1.0f);
    const bool e_tilt = h->tilt_rad > HANDLING_TILT_OFF_RAD * (wheels_active ? 1.8f : 1.0f);
    const float gain = (e_tremor ? 1.0f : 0.0f) + (e_vert ? 2.0f : 0.0f) + (e_tilt ? 2.0f : 0.0f);
    if (gain > 0.0f) {
        h->score = minf(HANDLING_SCORE_MAX, h->score + gain * dt);
    } else {
        h->score = h->score > SCORE_DECAY * dt ? h->score - SCORE_DECAY * dt : 0.0f;
    }

    // Landing impact and "calm" windows (the put-down test).
    if (mag - 1.0f > IMPACT_G || jit > 0.4f) {
        h->impact_s = 0.0f;
    } else {
        h->impact_s += dt;
    }
    const bool calm = jit < CALM_ACCEL_G && gm < CALM_GYRO_RPS && fabsf(mag - 1.0f) < CALM_STEADY_G;
    h->settle_s = calm ? h->settle_s + dt : 0.0f;
    const bool quiet = vib < HANDLING_VIB_OFF_G && h->rate < HANDLING_RATE_OFF_RPS && !wheels_active;
    h->quiet_s = quiet ? h->quiet_s + dt : 0.0f;

    uint32_t events = 0;
    switch (h->state) {
    case HANDLING_ON_GROUND:
        if (h->score >= HANDLING_SCORE_ON) {
            enter(h, HANDLING_PICKED_UP);
            h->handled_s = 0.0f;
            h->pose_unreliable = true;
            h->unreliable_s = 0.0f;
            h->settle_s = 0.0f;
            h->impact_s = 10.0f;
            h->pre_x = h->ref_x;  // remember the ground reference before the pick-up
            h->pre_y = h->ref_y;
            h->pre_z = h->ref_z;
            ++h->picks;
            events |= HANDLING_EV_PICKED_UP;
        } else if (h->quiet_s >= REF_QUIET_S && h->tilt_rad < HANDLING_TILT_OFF_RAD) {
            // At rest: follow slow changes of the ground (a ramp, a changed pad) without accepting a tilt gesture.
            const float k = alpha(dt, REF_TAU_S);
            unit(&h->ref_x, &h->ref_y, &h->ref_z, h->ref_x + k * (ux - h->ref_x), h->ref_y + k * (uy - h->ref_y),
                h->ref_z + k * (uz - h->ref_z));
        }
        break;
    case HANDLING_PICKED_UP:
    case HANDLING_CARRIED:
        h->handled_s += dt;
        update_sigma(h);
        if (h->state == HANDLING_PICKED_UP && h->handled_s >= HANDLING_CARRIED_S) {
            enter(h, HANDLING_CARRIED);
            events |= HANDLING_EV_CARRIED;
        }
        {
            const float need = h->impact_s < 1.0f ? HANDLING_SETTLE_FAST_S : HANDLING_SETTLE_S;
            if (h->settle_s >= need && h->handled_s > 0.5f) {
                h->ref_change_rad = angle_between(ux, uy, uz, h->pre_x, h->pre_y, h->pre_z);
                h->ref_x = ux;
                h->ref_y = uy;
                h->ref_z = uz;
                h->tilt_rad = 0.0f;
                h->score = 0.0f;
                h->unreliable_s = 0.0f;
                enter(h, HANDLING_PUT_DOWN);
                ++h->put_downs;
                events |= HANDLING_EV_PUT_DOWN;
            }
        }
        break;
    case HANDLING_PUT_DOWN:
        if (h->score >= HANDLING_SCORE_ON) {  // picked up again before the hold ended
            enter(h, HANDLING_PICKED_UP);
            h->settle_s = 0.0f;
            h->impact_s = 10.0f;
            ++h->picks;
            events |= HANDLING_EV_PICKED_UP;
        } else if (h->state_s >= HANDLING_PUT_DOWN_HOLD_S) {
            enter(h, HANDLING_ON_GROUND);
            events |= HANDLING_EV_SETTLED;
        }
        break;
    }
    if (h->pose_unreliable && !handling_handled(h)) {
        h->unreliable_s += dt;
        if (h->unreliable_s > HANDLING_UNRELIABLE_S) {
            h->pose_unreliable = false;
        }
    }
    h->on_stand = h->state == HANDLING_ON_GROUND && in->wheels_free && quiet;

    // Gestures: opt-in, never while the robot drives or is armed.
    const bool gate = in->gestures && !in->driving && !in->armed && !wheels_active;
    events |= tilt_wake(h, dt, gate);
    events |= shake(h, dt, gate, hp);
    events |= tap2(h, dt, gate && h->state == HANDLING_ON_GROUND && h->state_s >= TAP_AFTER_HANDLING_S, hp_mag);

    h->events = events;
    return events;
}
