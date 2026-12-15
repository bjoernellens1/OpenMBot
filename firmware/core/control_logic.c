/* SPDX-License-Identifier: MIT */

#include <math.h>
#include <string.h>

#include "control_logic.h"

#define DEG_TO_RAD 0.017453292519943295f
#define RAD_S_TO_RPM 9.549296585513720f
#define CORR_SLEW_PER_S 8.0f   // rad/s per second (and m/s per second) the corrections may change
#define SLOPE_FADE_V 0.05f     // m/s: the slope feedforward fades in below this speed
#define SPEED_LOOP_MIN_V 0.02f // m/s: no speed correction around standstill

void ctl_params_default(ctl_params_t *p) {
    *p = (ctl_params_t){
        .mode = CTL_MODE_PROFILE | CTL_MODE_FF | CTL_MODE_YAW | CTL_MODE_SLOPE | CTL_MODE_TIP,
        // Observed on the robot (docs/CONTROL.md): the shield reaches about 90 % of the commanded rpm; wheel
        // radius 31.9 mm and track 106 mm measured. UNQUALIFIED until the bench protocol has been run.
        .gain_l = 0.90f, .gain_r = 0.90f, .radius_m = 0.0319f, .half_track_m = 0.053f, .rpm_min = 0.0f, .lag_s = 0.10f,
        .a_lin = 1.0f, .a_lin_dec = 1.5f, .j_lin = 15.0f,
        .a_ang = 6.0f, .a_ang_dec = 9.0f, .j_ang = 60.0f,
        .kp_w = 0.3f, .ki_w = 1.5f, .kh = 1.5f, .w_corr_max = 0.6f, .h_err_max = 0.35f,
        .kp_v = 0.3f, .ki_v = 0.0f, .v_corr_max = 0.08f,
        .fit_n = 5.0f,
        .slope_k = 0.0f,
        .tip_pitch_soft = 0.17f, .tip_pitch_hard = 0.35f, .tip_roll_soft = 0.12f, .tip_roll_hard = 0.30f,
        .tip_min_scale = 0.3f,
    };
}

static bool in_range(float x, float lo, float hi) {
    return isfinite(x) && x >= lo && x <= hi;
}

bool ctl_params_sane(const ctl_params_t *p) {
    return in_range(p->mode, 0, 63) && in_range(p->gain_l, 0.3f, 2.0f) && in_range(p->gain_r, 0.3f, 2.0f)
        && in_range(p->radius_m, 0.02f, 0.05f) && in_range(p->half_track_m, 0.03f, 0.09f)
        && in_range(p->rpm_min, 0, 40) && in_range(p->lag_s, 0, 0.5f) && in_range(p->a_lin, 0.05f, 3) && in_range(p->a_lin_dec, 0.05f, 4)
        && in_range(p->j_lin, 0.5f, 100) && in_range(p->a_ang, 0.2f, 20) && in_range(p->a_ang_dec, 0.2f, 30)
        && in_range(p->j_ang, 1, 400) && in_range(p->kp_w, 0, 5) && in_range(p->ki_w, 0, 20)
        && in_range(p->kh, 0, 10) && in_range(p->w_corr_max, 0, 2) && in_range(p->h_err_max, 0.02f, 1)
        && in_range(p->kp_v, 0, 5) && in_range(p->ki_v, 0, 20) && in_range(p->v_corr_max, 0, 0.2f)
        && in_range(p->fit_n, 2, CTL_FIT_MAX) && in_range(p->slope_k, 0, 2)
        && in_range(p->tip_pitch_soft, 0.02f, 1) && in_range(p->tip_pitch_hard, 0.03f, 1.2f)
        && p->tip_pitch_hard > p->tip_pitch_soft && in_range(p->tip_roll_soft, 0.02f, 1)
        && in_range(p->tip_roll_hard, 0.03f, 1.2f) && p->tip_roll_hard > p->tip_roll_soft
        && in_range(p->tip_min_scale, 0.1f, 1);
}

static void reset_loops(ctl_t *c) {
    mprof_reset(&c->pv);
    mprof_reset(&c->pw);
    c->yaw_ref = 0.0f;
    c->yaw_ref_valid = false;
    c->iw = c->iv = c->w_corr = c->v_corr = 0.0f;
    c->tip_scale = 1.0f;
    c->slope_ff = 0.0f;
}

void ctl_reset(ctl_t *c) {
    memset(c, 0, sizeof(*c));
    reset_loops(c);
}

bool ctl_wheel_push(ctl_t *c, unsigned wheel, int64_t t_us, int32_t deg) {
    ctl_wheel_est_t *e = &c->wheel[wheel & 1u];
    if (e->count > 0) {
        const unsigned newest = (e->head + CTL_FIT_MAX - 1) % CTL_FIT_MAX;
        if (t_us <= e->t_us[newest]) {
            return false;
        }
    }
    e->t_us[e->head] = t_us;
    e->deg[e->head] = deg;
    e->head = (uint8_t)((e->head + 1) % CTL_FIT_MAX);
    if (e->count < CTL_FIT_MAX) {
        ++e->count;
    }
    return true;
}

bool ctl_wheel_slope(const ctl_wheel_est_t *e, unsigned n, float *deg_per_s) {
    if (n > e->count) {
        n = e->count;
    }
    if (n < 2) {
        return false;
    }
    const unsigned newest = (e->head + CTL_FIT_MAX - 1) % CTL_FIT_MAX;
    float t[CTL_FIT_MAX], d[CTL_FIT_MAX];
    float tm = 0.0f, dm = 0.0f;
    for (unsigned i = 0; i < n; ++i) {
        const unsigned k = (newest + CTL_FIT_MAX - i) % CTL_FIT_MAX;
        t[i] = (float)(e->t_us[k] - e->t_us[newest]) * 1e-6f;
        d[i] = (float)(int32_t)((uint32_t)e->deg[k] - (uint32_t)e->deg[newest]);  // wrap-safe
        tm += t[i];
        dm += d[i];
    }
    tm /= (float)n;
    dm /= (float)n;
    float stt = 0.0f, std = 0.0f;
    for (unsigned i = 0; i < n; ++i) {
        stt += (t[i] - tm) * (t[i] - tm);
        std += (t[i] - tm) * (d[i] - dm);
    }
    if (!(stt > 1e-12f)) {
        return false;
    }
    *deg_per_s = std / stt;
    return true;
}

void ctl_update_speeds(ctl_t *c, const ctl_params_t *p) {
    unsigned n = (unsigned)(p->fit_n + 0.5f);
    float dps[2];
    const bool ok = ctl_wheel_slope(&c->wheel[0], n, &dps[0]) && ctl_wheel_slope(&c->wheel[1], n, &dps[1]);
    c->speed_valid = ok;
    if (!ok) {
        return;
    }
    c->v_left = dps[0] * DEG_TO_RAD * p->radius_m;
    c->v_right = dps[1] * DEG_TO_RAD * p->radius_m;
    c->v_wheel = 0.5f * (c->v_left + c->v_right);
    c->w_wheel = (c->v_right - c->v_left) / (2.0f * p->half_track_m);
}

static float clampf(float x, float lo, float hi) {
    return x < lo ? lo : (x > hi ? hi : x);
}

static float wrap_pi(float a) {
    a = fmodf(a + 3.14159265f, 6.2831853f);
    if (a < 0.0f) {
        a += 6.2831853f;
    }
    return a - 3.14159265f;
}

static float slew(float current, float target, float max_step) {
    return current + clampf(target - current, -max_step, max_step);
}

// Scale in [tip_min_scale, 1] from the larger of the pitch and roll margins.
static float tip_scale(const ctl_params_t *p, float pitch, float roll) {
    const float sp = clampf((p->tip_pitch_hard - fabsf(pitch)) / (p->tip_pitch_hard - p->tip_pitch_soft), 0.0f, 1.0f);
    const float sr = clampf((p->tip_roll_hard - fabsf(roll)) / (p->tip_roll_hard - p->tip_roll_soft), 0.0f, 1.0f);
    const float s = fminf(sp, sr);
    return p->tip_min_scale + (1.0f - p->tip_min_scale) * s;
}

void ctl_step(ctl_t *c, const ctl_params_t *p, const ctl_input_t *in, float dt, ctl_output_t *out) {
    memset(out, 0, sizeof(*out));
    if (!in->active || !(dt > 0.0f) || !isfinite(in->v_target) || !isfinite(in->w_target)) {
        reset_loops(c);
        return;
    }
    const unsigned mode = (unsigned)p->mode;
    const float vt = clampf(in->v_target, -CTL_V_MAX, CTL_V_MAX);
    float wt = clampf(in->w_target, -CTL_W_MAX, CTL_W_MAX);

    // Tip protection: the limits tighten with the larger of pitch and roll.
    const bool att = in->att_valid && isfinite(in->pitch_rad) && isfinite(in->roll_rad);
    c->tip_scale = ((mode & CTL_MODE_TIP) && att) ? tip_scale(p, in->pitch_rad, in->roll_rad) : 1.0f;
    const float s_tip = c->tip_scale;
    wt = clampf(wt, -CTL_W_MAX * s_tip, CTL_W_MAX * s_tip);

    float v_prof = vt, w_prof = wt;
    if (mode & CTL_MODE_PROFILE) {
        const mprof_limits_t lin = {p->a_lin * s_tip, p->a_lin_dec * s_tip, p->j_lin * s_tip};
        const mprof_limits_t ang = {p->a_ang * s_tip, p->a_ang_dec * s_tip, p->j_ang * s_tip};
        v_prof = mprof_step(&c->pv, vt, &lin, dt);
        w_prof = mprof_step(&c->pw, wt, &ang, dt);
    } else {
        c->pv.v = vt;
        c->pw.v = wt;
        c->pv.a = c->pw.a = 0.0f;
    }

    // Yaw loop on the fused gyro yaw: heading hold + rate PI around the profile.
    const bool yaw_on = (mode & CTL_MODE_YAW) && in->w_valid && !in->inhibit && isfinite(in->w_meas)
        && isfinite(in->yaw_meas);
    float w_corr_target = 0.0f;
    if (yaw_on) {
        if (!c->yaw_ref_valid) {
            c->yaw_ref = in->yaw_meas;
            c->yaw_ref_valid = true;
        }
        c->yaw_ref = wrap_pi(c->yaw_ref + w_prof * dt);
        float herr = wrap_pi(c->yaw_ref - in->yaw_meas);
        if (fabsf(herr) > p->h_err_max) {  // the reference never runs away from a blocked robot
            herr = copysignf(p->h_err_max, herr);
            c->yaw_ref = wrap_pi(in->yaw_meas + herr);
        }
        const float e = w_prof + p->kh * herr - in->w_meas;
        c->iw = clampf(c->iw + p->ki_w * e * dt, -p->w_corr_max, p->w_corr_max);
        const float raw = p->kh * herr + p->kp_w * e + c->iw;
        w_corr_target = clampf(raw, -p->w_corr_max, p->w_corr_max);
        // Anti-windup: back out what the saturation removed from the integral.
        c->iw = clampf(c->iw - (raw - w_corr_target), -p->w_corr_max, p->w_corr_max);
    } else {
        c->yaw_ref_valid = false;
        c->iw = 0.0f;
    }
    c->w_corr = slew(c->w_corr, w_corr_target, CORR_SLEW_PER_S * dt);

    // Linear speed loop.
    const bool speed_on = (mode & CTL_MODE_SPEED) && in->v_valid && !in->inhibit && isfinite(in->v_meas)
        && fabsf(v_prof) > SPEED_LOOP_MIN_V;
    float v_corr_target = 0.0f;
    if (speed_on) {
        const float e = v_prof - in->v_meas;
        c->iv = clampf(c->iv + p->ki_v * e * dt, -p->v_corr_max, p->v_corr_max);
        const float raw = p->kp_v * e + c->iv;
        v_corr_target = clampf(raw, -p->v_corr_max, p->v_corr_max);
        c->iv = clampf(c->iv - (raw - v_corr_target), -p->v_corr_max, p->v_corr_max);
    } else {
        c->iv = 0.0f;
    }
    c->v_corr = slew(c->v_corr, v_corr_target, CORR_SLEW_PER_S * dt);

    // Slope feedforward: gravity loads the motors on a ramp, so the commanded speed grows uphill.
    c->slope_ff = 0.0f;
    if ((mode & CTL_MODE_SLOPE) && att && p->slope_k > 0.0f && v_prof != 0.0f) {
        const float fade = clampf(fabsf(v_prof) / SLOPE_FADE_V, 0.0f, 1.0f);
        // Gravity pulls toward -x when the nose is up: the same signed term helps a reversing robot downhill.
        c->slope_ff = p->slope_k * sinf(in->pitch_rad) * fade;
    }

    // Lag lead: the shield's speed loop is a lag of about lag_s, so adding lag_s * (profile acceleration) to
    // the command makes the wheels follow the profile with the dead time only.
    const float lead = (mode & CTL_MODE_FF) ? p->lag_s : 0.0f;
    float v_out = clampf(v_prof + lead * c->pv.a + c->v_corr + c->slope_ff, -CTL_V_MAX, CTL_V_MAX);
    float w_out = clampf(w_prof + lead * c->pw.a + c->w_corr, -CTL_W_MAX, CTL_W_MAX);
    out->v_prof = v_prof;
    out->w_prof = w_prof;
    out->v_out = v_out;
    out->w_out = w_out;

    // Mix to wheels.
    const bool ff = (mode & CTL_MODE_FF) != 0;
    const float radius = ff ? p->radius_m : CTL_NOMINAL_RADIUS_M;
    const float half = ff ? p->half_track_m : CTL_NOMINAL_HALF_TRACK_M;
    float rpm[2];
    for (unsigned i = 0; i < 2; ++i) {
        const float speed = v_out + (i ? w_out : -w_out) * half;
        const float want = speed / radius * RAD_S_TO_RPM;  // wheel rotation the body motion needs
        float cmd = want;
        if (ff) {
            cmd = want / (i ? p->gain_r : p->gain_l);
            if (p->rpm_min > 0.0f && fabsf(want) > 0.5f && fabsf(cmd) < p->rpm_min) {
                cmd = copysignf(p->rpm_min, cmd);
            }
        }
        rpm[i] = cmd;
    }
    const float peak = fmaxf(fabsf(rpm[0]), fabsf(rpm[1]));
    if (peak > CTL_RPM_MAX) {
        rpm[0] *= CTL_RPM_MAX / peak;
        rpm[1] *= CTL_RPM_MAX / peak;
        out->limited = true;
    }
    out->left_rpm = rpm[0];
    out->right_rpm = rpm[1];
}
