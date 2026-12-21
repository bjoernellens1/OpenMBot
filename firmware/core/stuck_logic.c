/* SPDX-License-Identifier: MIT */
// Stuck / lifted detector, see stuck_logic.h and docs/STUCK.md. No allocation, no unbounded loop: every
// loop runs over a fixed ring or three axes.

#include "stuck_logic.h"
#include "stuck_fp32.h"

#include <math.h>
#include <string.h>

#define G_MPS2 9.80665f
#define RAD_20_DEG 0.3491f

// Confidences and timings of the fusion.
#define C_ON 0.60f
#define C_OFF 0.30f
#define C_FAST 0.85f
#define MIN_ON_FAST_S 0.20f
#define SLIP_MIN_S 0.30f
#define SLIP_OFF_S 0.50f
#define STUCK_OFF_S 0.30f
#define IDLE_CLEAR_S 0.50f
#define LIFT_MIN_ON_S 0.30f
#define VIB_CAP_SQ (0.04f * 0.04f)
#define IMPACT_G 0.12f
#define IMPACT_HOLD_S 1.5f

static float clampf(float v, float lo, float hi) {
    return v < lo ? lo : (v > hi ? hi : v);
}

static float ema_k(float dt, float tau) {
    return dt / (tau + dt);
}

void stuck_reset(stuck_t *s) {
    memset(s, 0, sizeof(*s));
    s->floor_g = 0.003f;
}

const char *stuck_state_name(stuck_state_t state) {
    switch (state) {
    case STUCK_SLIPPING: return "slipping";
    case STUCK_STUCK: return "stuck";
    case STUCK_LIFTED: return "lifted";
    default: return "ok";
    }
}

// Wheel speed change and IMU velocity change over the last ~0.3 s, from the ring; false when it is too short.
static bool window_dv(const stuck_t *s, float *dv_wheel, float *dv_imu) {
    for (unsigned k = 0; k < s->speed_n; ++k) {
        const unsigned idx = (s->speed_head + STUCK_SPEED_RING - 1 - k) % STUCK_SPEED_RING;
        if (s->clock_s - s->speed_t[idx] >= 0.3f) {
            *dv_wheel = s->v_s - s->speed_v[idx];
            *dv_imu = s->cum_imu_mps - s->speed_i[idx];
            return true;
        }
    }
    return false;
}

// IMU channels: vibration, rest floor, driving reference, gravity tilt, free fall, linear response.
static void imu_step(stuck_t *s, const stuck_in_t *in, float dt, float *tilt, bool *level) {
    const float a[3] = {in->ax_g, in->ay_g, in->az_g};
    const float mag = sqrtf(a[0] * a[0] + a[1] * a[1] + a[2] * a[2]);
    s->mag_g = mag;
    if (!s->imu_init) {
        s->imu_init = true;
        for (int i = 0; i < 3; ++i) {
            s->slow[i] = a[i];
            s->gref[i] = mag > 0.5f ? a[i] / mag : (i == 2 ? 1.0f : 0.0f);
        }
        s->fwd_base = a[0];
        s->vib_sq = 0.0f;
    }
    // 5-25 Hz band: pair means are already low-passed by the pair spacing; a 4 Hz one-pole high-pass
    // removes gravity, tilt and the acceleration of the body itself.
    const float ks = ema_k(dt, 0.04f);
    float e = 0.0f;
    for (int i = 0; i < 3; ++i) {
        const float delta = a[i] - s->slow[i];
        const float hp = delta;
        s->slow[i] += ks * clampf(delta, -0.05f, 0.05f);  // a spike must not ring in the high-pass
        e += hp * hp;
    }
    // An impact must not blind the channel for seconds: one window counts at most (40 mg)^2.
    if (s->blank_s > 0.0f) {
        s->blank_s -= dt;  // the ring-down of an impact is not driving vibration
    } else {
        s->vib_sq += ema_k(dt, 0.12f) * (fminf(e, VIB_CAP_SQ) - s->vib_sq);
    }
    s->vib_raw_g = sqrtf(s->vib_sq);
    // Excess over the sensor's own noise floor, in quadrature: the thresholds are about the robot, not the chip.
    s->vib_g = sqrtf(fmaxf(s->vib_sq - s->floor_g * s->floor_g, 0.0f));

    // Gravity direction against a slow level reference (frozen while the wheels spin).
    *level = mag > 0.8f && mag < 1.2f;
    float dot = 1.0f;
    if (*level) {
        float u[3];
        for (int i = 0; i < 3; ++i) {
            u[i] = a[i] / mag;
        }
        dot = u[0] * s->gref[0] + u[1] * s->gref[1] + u[2] * s->gref[2];
        if (s->spin_s <= 0.0f) {
            const float kg = ema_k(dt, 2.0f);
            float norm = 0.0f;
            for (int i = 0; i < 3; ++i) {
                s->gref[i] += kg * (u[i] - s->gref[i]);
                norm += s->gref[i] * s->gref[i];
            }
            norm = sqrtf(norm);
            if (norm > 0.1f) {
                for (int i = 0; i < 3; ++i) {
                    s->gref[i] /= norm;
                }
            }
        }
    }
    *tilt = acosf(clampf(dot, -1.0f, 1.0f));

    // Rest floor: vibration level while nothing moves.
    if (s->spin_s <= 0.0f && s->idle_s > 0.5f && fabsf(mag - 1.0f) < 0.03f) {
        s->floor_g += ema_k(dt, 2.0f) * (clampf(s->vib_raw_g, 0.001f, 0.02f) - s->floor_g);
    }
    // Free fall.
    if (mag < 0.5f) {
        s->fall_s += dt;
        if (s->fall_s >= 0.04f) {
            s->fall_hold_s = 1.0f;
        }
    } else {
        s->fall_s = 0.0f;
    }
}

// Linear channel: the wheel speed change against the velocity change the IMU integrates over the same window.
static void linear_step(stuck_t *s, const stuck_in_t *in, float dt) {
    float dvw = 0.0f, dvi = 0.0f;
    const bool have = window_dv(s, &dvw, &dvi);
    if (!have || fabsf(dvw) < 0.05f) {
        s->fwd_base += ema_k(dt, 1.5f) * (in->ax_g - s->fwd_base);
    }
    s->cum_imu_mps += (in->ax_g - s->fwd_base) * G_MPS2 * dt;
    // Impact: a sharp deceleration against the direction of travel that the wheels do NOT follow. The spike is a
    // candidate; 60 ms later it counts only if the wheel speed has not changed (a commanded deceleration would
    // have slowed the wheels by then) and the IMU is quiet again.
    if (s->imp_cand_s > 0.0f) {
        s->imp_cand_s -= dt;
        if (s->imp_cand_s <= 0.0f) {
            const float change = fabsf(s->v_s - s->imp_cand_v);
            if (change < 0.08f * fabsf(s->imp_cand_v) && fabsf(in->ax_g - s->fwd_base) < 0.15f
                    && fabsf(s->v_s) >= 0.1f) {
                s->impact_hold_s = IMPACT_HOLD_S;
                s->blank_s = 0.12f;
                s->vib_sq = s->floor_g * s->floor_g;  // the impact itself is not driving vibration
                s->moving_hold_s = 0.0f;
                s->hit_hold_s = 0.0f;
            }
        }
    } else {
        const float raw = in->ax_g - s->fwd_base;
        const float dir = s->v_s > 0.0f ? 1.0f : -1.0f;
        if (fabsf(s->v_s) >= 0.1f && raw * dir < -IMPACT_G) {
            s->imp_cand_s = 0.06f;
            s->imp_cand_v = s->v_s;
        }
    }
    if (have && fabsf(dvw) >= 0.08f) {
        const float r = dvi * (dvw > 0.0f ? 1.0f : -1.0f) / fabsf(dvw);
        if (r > 0.6f) {
            s->hit_hold_s = 0.8f;
            s->lin_s = 0.0f;
            s->lin_hold_s = 0.0f;
        } else if (r < 0.25f) {
            s->lin_s += dt;
            s->lin_hold_s = 1.0f;
        }
    } else {
        s->lin_hold_s -= dt;
        if (s->lin_hold_s <= 0.0f) {
            s->lin_hold_s = 0.0f;
            s->lin_s = 0.0f;
        }
    }
    s->lin_conf = (s->lin_s >= 0.2f && s->lin_hold_s > 0.0f && s->hit_hold_s <= 0.0f) ? 0.5f : 0.0f;
}

// Sonar channel: range against the wheel-implied travel.
static void sonar_step(stuck_t *s, const stuck_in_t *in, float dt) {
    s->sonar_hold_s -= dt;
    if (in->sonar_new) {
        if (!(in->sonar_m > 0.0f && in->sonar_m <= STUCK_SONAR_MAX_M)) {
            s->sonar_n = 0;
            s->sonar_conf = 0.0f;
        } else {
            const unsigned head = s->sonar_head;
            s->sonar_t[head] = s->clock_s;
            s->sonar_travel[head] = s->cum_travel_m;
            s->sonar_yaw[head] = s->cum_yaw_rad;
            s->sonar_range[head] = in->sonar_m;
            s->sonar_head = (uint8_t)((head + 1) % STUCK_SONAR_RING);
            if (s->sonar_n < STUCK_SONAR_RING) {
                ++s->sonar_n;
            }
            if (s->spin_s > 0.0f) {
                // Newest-to-oldest: the shortest window that holds enough wheel travel.
                for (unsigned k = 1; k < s->sonar_n; ++k) {
                    const unsigned idx = (head + STUCK_SONAR_RING - k) % STUCK_SONAR_RING;
                    const float travel = s->cum_travel_m - s->sonar_travel[idx];
                    if (fabsf(travel) < STUCK_SONAR_TRAVEL_M) {
                        continue;
                    }
                    if (fabsf(s->cum_yaw_rad - s->sonar_yaw[idx]) <= 0.08f) {
                        const float dr = s->sonar_range[idx] - in->sonar_m;  // > 0: the target came closer
                        s->sonar_hold_s = 0.3f;
                        if (fabsf(dr) < STUCK_SONAR_SAME_M) {
                            s->sonar_conf = 0.85f;
                        } else if (dr * travel > 0.0f && fabsf(dr) >= 0.6f * fabsf(travel)) {
                            s->sonar_conf = 0.0f;
                            s->moving_hold_s = 0.4f;
                        } else if (fabsf(dr) < 0.3f * fabsf(travel)) {
                            s->sonar_conf = 0.5f;
                        } else {
                            s->sonar_conf = 0.0f;
                        }
                    }
                    break;
                }
            }
        }
    }
    if (s->sonar_hold_s <= 0.0f || s->spin_s <= 0.0f) {
        s->sonar_conf = 0.0f;
    }
}

stuck_state_t stuck_step(stuck_t *s, const stuck_in_t *in) {
    const float dt = in->dt_s;
    if (!(dt > 0.0f && dt < 0.5f)) {
        return s->state;
    }
    s->clock_s += dt;
    const float dl = in->dl_m, dr = in->dr_m;
    const float ds = 0.5f * (dl + dr);
    s->cum_travel_m += ds;
    s->cum_yaw_rad += (dr - dl) / STUCK_TRACK_M;
    const float v = ds / dt, w = (dr - dl) / STUCK_TRACK_M / dt;
    const float kv = ema_k(dt, 0.1f);
    s->v_s += kv * (v - s->v_s);
    s->w_s += kv * (w - s->w_s);
    if (in->gyro_ok) {
        s->g_s += kv * (in->gyro_rps - s->g_s);
    } else {
        s->g_s = 0.0f;
    }

    const bool spinning = fabsf(s->v_s) >= STUCK_V_SPIN_MPS || fabsf(s->w_s) >= STUCK_W_SPIN_RPS;
    if (spinning) {
        s->spin_s += dt;
        s->idle_s = 0.0f;
    } else {
        s->idle_s += dt;
        if (s->idle_s > 0.3f) {
            s->spin_s = 0.0f;
        }
    }
    if (fabsf(s->v_s) >= STUCK_V_SPIN_MPS && fabsf(s->w_s) < 0.5f && dl * dr > 0.0f) {
        s->straight_s += dt;
    } else {
        s->straight_s = 0.0f;
    }
    s->moving_hold_s = fmaxf(0.0f, s->moving_hold_s - dt);
    s->hit_hold_s = fmaxf(0.0f, s->hit_hold_s - dt);
    s->fall_hold_s = fmaxf(0.0f, s->fall_hold_s - dt);
    s->impact_hold_s = fmaxf(0.0f, s->impact_hold_s - dt);

    // Gyro confirms the wheels turn the body.
    if (in->gyro_ok && fabsf(s->w_s) >= STUCK_W_SPIN_RPS && fabsf(s->g_s) >= 0.5f * fabsf(s->w_s)) {
        s->moving_hold_s = fmaxf(s->moving_hold_s, 0.3f);
    }

    float tilt = 0.0f;
    bool level = false;
    if (in->accel_ok) {
        imu_step(s, in, dt, &tilt, &level);
        linear_step(s, in, dt);
    } else {
        s->lin_conf = 0.0f;
    }
    sonar_step(s, in, dt);
    s->speed_t[s->speed_head] = s->clock_s;
    s->speed_v[s->speed_head] = s->v_s;
    s->speed_i[s->speed_head] = s->cum_imu_mps;
    s->speed_head = (uint8_t)((s->speed_head + 1) % STUCK_SPEED_RING);
    if (s->speed_n < STUCK_SPEED_RING) {
        ++s->speed_n;
    }

    const bool veto = s->moving_hold_s > 0.0f || s->hit_hold_s > 0.0f;
    // Track whether real ground acceleration or body rotation was confirmed during this spin episode.
    // Prevents smooth flat floors with quiet IMU vibration from falsely triggering quiet-only STUCK_LIFTED,
    // while clearing immediately on stop, vertical pickup acceleration, tilt, or free-fall.
    if (s->spin_s <= 0.0f || s->fall_hold_s > 0.0f
            || (in->accel_ok && ((in->az_g - 1.0f) > 0.12f || (level && tilt > 0.20f)))) {
        s->ground_confirmed = false;
    } else if (spinning && veto) {
        s->ground_confirmed = true;
    }
    // Driving reference: vibration level while motion is confirmed.
    if (in->accel_ok && spinning && s->impact_hold_s <= 0.0f && s->vib_g > 1.5f * STUCK_VIB_STILL_G) {
        if (s->ref_s <= 0.0f) {
            s->ref_g = s->vib_g;
        }
        s->ref_s += dt;
        s->ref_g += ema_k(dt, 3.0f) * (s->vib_g - s->ref_g);
    }
    const bool ref_valid = s->ref_s >= 0.6f;

    // Rotational channel.
    s->slip_s = in->slip ? fminf(s->slip_s + dt, 2.0f) : fmaxf(0.0f, s->slip_s - 2.0f * dt);
    if (in->gyro_ok && fabsf(s->w_s) >= STUCK_W_SPIN_RPS && fabsf(s->g_s) < 0.25f * fabsf(s->w_s)) {
        s->rot_s += dt;
    } else {
        s->rot_s = 0.0f;
    }
    s->rot_conf = s->rot_s >= 0.25f ? 0.7f : (s->slip_s >= 0.2f ? 0.35f : 0.0f);

    uint8_t ev = 0;
    float c_vib = 0.0f;
    // Hysteresis: once the driving signature is missing it takes 30 % more than the threshold to bring it back.
    if (!in->accel_ok) {
        s->vib_on = false;
    } else if (s->vib_on) {
        s->vib_on = s->vib_g < 1.3f * STUCK_VIB_STILL_G;
    } else {
        s->vib_on = s->vib_g < STUCK_VIB_STILL_G;
    }
    const bool vib_low = s->vib_on;
    if (vib_low && s->straight_s >= 0.5f && !veto) {
        c_vib = 0.45f;
        if (STUCK_VIB_SOLO && ref_valid && s->vib_g < 0.5f * s->ref_g && s->straight_s >= 1.0f) {
            c_vib = 0.65f;
        }
        ev |= STUCK_EV_VIB;
    }
    float c_lin = s->lin_conf;
    if (veto) {
        c_lin = 0.0f;
    }
    if (s->impact_hold_s > 0.0f && !veto) {
        c_lin = fmaxf(c_lin, 0.35f);
    }
    if (c_lin > 0.0f) {
        ev |= STUCK_EV_LINEAR;
    }
    const float c_sonar = s->sonar_conf;
    if (c_sonar > 0.0f) {
        ev |= STUCK_EV_SONAR;
    }
    const float c_rot = s->rot_conf;
    if (c_rot > 0.0f) {
        ev |= STUCK_EV_ROT;
    }
    if (veto) {
        ev |= STUCK_EV_MOVING;
    }
    float conf = 1.0f - (1.0f - c_vib) * (1.0f - c_lin) * (1.0f - c_sonar) * (1.0f - c_rot);
    if (!spinning) {
        conf = 0.0f;
    }

    // Distilled compact FP32 temporal classifier (stuck_fp32.h, 1192 B .rodata, 0 B static DRAM).
    const float yaw_mis = in->gyro_ok
        ? fminf(1.0f, fabsf(s->w_s - s->g_s) / fmaxf(0.35f, fabsf(s->w_s)))
        : 0.0f;
    const float fx[STUCK_FP32_IN] = {
        fminf(1.0f, fabsf(s->v_s) / 0.35f),
        fminf(1.0f, fabsf(s->w_s) / 2.0f),
        fminf(1.0f, fabsf(s->g_s) / 2.0f),
        yaw_mis,
        fminf(1.0f, s->spin_s / 1.5f),
        fminf(1.0f, s->straight_s / 1.5f),
        fminf(1.0f, s->vib_g / 0.04f),
        ref_valid ? fminf(1.5f, s->vib_g / fmaxf(0.008f, s->ref_g)) : 0.5f,
        fminf(1.0f, fabsf(s->mag_g - 1.0f) / 0.45f),
        fminf(1.0f, tilt / 0.65f),
        s->lin_conf,
        s->sonar_conf,
        s->rot_conf,
        veto ? 1.0f : 0.0f,
        fminf(1.0f, s->fall_hold_s / 0.5f),
        fminf(1.0f, s->impact_hold_s / 1.5f),
    };
    stuck_fp32_eval(fx, s->fp32_probs);
    s->slip_prob = (spinning && !veto) ? fminf(1.0f, s->fp32_probs[1] + s->fp32_probs[2]) : 0.0f;
#ifndef STUCK_DISABLE_FP32
    if (spinning && !veto && s->spin_s >= 0.20f) {
        const float fp_stuck = s->fp32_probs[2];
        const float fp_slip = s->fp32_probs[1];
        // Calibrated FP32 probability assists stuck/slip confidence (hard veto & spinning gate intact).
        if (fp_stuck >= 0.60f) {
            conf = fmaxf(conf, fp_stuck);
        } else if (fp_stuck + fp_slip >= 0.52f) {
            conf = fmaxf(conf, 0.50f * (fp_stuck + fp_slip));
        }
    }
#endif
    s->conf = conf;

    // Lifted channels.
    float lift = 0.0f;
    // Hysteresis: the quiet flag turns off only above 1.5 x the threshold.
    const float quiet_thr = s->quiet_on ? 1.5f * STUCK_VIB_QUIET_G : STUCK_VIB_QUIET_G;
    s->quiet_on = in->accel_ok && s->vib_g < quiet_thr;
    if (in->accel_ok && s->spin_s >= 0.4f && s->quiet_on && !s->ground_confirmed
            && fabsf(s->mag_g - 1.0f) < 0.03f && !veto && s->impact_hold_s <= 0.0f) {
        lift = 0.65f;
        ev |= STUCK_EV_QUIET;
    }
    if (in->accel_ok && level && s->spin_s >= 0.2f && tilt > RAD_20_DEG && !veto) {
        lift = fmaxf(lift, 0.7f);
        ev |= STUCK_EV_TILT;
    }
    if (s->fall_hold_s > 0.0f) {
        lift = fmaxf(lift, 0.9f);
        ev |= STUCK_EV_FALL;
    }
#ifndef STUCK_DISABLE_FP32
    if (spinning && !veto && s->impact_hold_s <= 0.0f && s->fp32_probs[3] >= 0.72f
            && ((s->quiet_on && !s->ground_confirmed) || (level && tilt > 0.28f) || s->fall_hold_s > 0.0f)) {
        lift = fmaxf(lift, 0.85f * s->fp32_probs[3]);
    }
#endif
    s->lift_conf = lift;
    s->evidence = ev;
    s->lift_on_s = lift >= C_ON ? s->lift_on_s + dt : fmaxf(0.0f, s->lift_on_s - 2.0f * dt);

    // State machine.
    if (conf >= C_ON) {
        s->on_s += dt;
        s->off_s = 0.0f;
    } else {
        s->off_s += dt;
        s->on_s = fmaxf(0.0f, s->on_s - 2.0f * dt);
    }
    if (conf >= C_OFF) {
        s->slip_on_s += dt;
        s->slip_off_s = 0.0f;
    } else {
        s->slip_on_s = 0.0f;
        s->slip_off_s += dt;
    }
    const float need_on = conf >= C_FAST ? MIN_ON_FAST_S : STUCK_MIN_ON_S;
    const bool want_lift = s->fall_hold_s > 0.0f || s->lift_on_s >= LIFT_MIN_ON_S;
    stuck_state_t next = s->state;
    switch (s->state) {
    case STUCK_LIFTED:
        if (lift < C_OFF && s->fall_hold_s <= 0.0f && s->idle_s >= IDLE_CLEAR_S) {
            next = STUCK_OK;
        }
        break;
    case STUCK_STUCK:
        if (want_lift) {
            next = STUCK_LIFTED;
        } else if (s->idle_s >= IDLE_CLEAR_S || s->slip_off_s >= STUCK_OFF_S) {
            next = STUCK_OK;
        }
        break;
    default:
        if (want_lift) {
            next = STUCK_LIFTED;
        } else if (s->on_s >= need_on) {
            next = STUCK_STUCK;
        } else if (s->state == STUCK_OK && s->slip_on_s >= SLIP_MIN_S) {
            next = STUCK_SLIPPING;
        } else if (s->state == STUCK_SLIPPING && s->slip_off_s >= SLIP_OFF_S) {
            next = STUCK_OK;
        }
        break;
    }
    if (next != s->state) {
        s->state = next;
        s->state_s = 0.0f;
        ++s->transitions;
        s->on_s = next == STUCK_STUCK ? s->on_s : 0.0f;
    } else {
        s->state_s += dt;
    }
    return s->state;
}
