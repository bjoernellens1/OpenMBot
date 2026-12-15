/* SPDX-License-Identifier: MIT */
// Gyro-aided attitude filter (Mahony-style complementary filter with gyro x/y bias integral) and
// its accelerometer gate. See attitude_logic.h and docs/DRIVERS.md "Attitude".
#include "attitude_logic.h"

#include <math.h>

#define ATT_MAX_DT_S 0.2f
#define KP_PER_S 0.667f            // accelerometer correction rate at weight 1 (time constant 1.5 s)
#define KI_PER_S2 0.05f            // bias integral gain (kp^2 / 4: critically damped)
#define SETTLE_S 2.0f              // after (re)initialisation the correction is 4x faster
#define SETTLE_GAIN 4.0f
#define BIAS_CLAMP_RPS 0.052f      // 3 deg/s
#define STILL_BIAS_TAU_S 3.0f      // at rest the x/y bias follows the raw gyro
#define STILL_GYRO_RPS 0.026f      // 1.5 deg/s: only then is a window trusted as "no rotation"
#define V_TAU_S 0.05f              // wheel speed smoothing before differentiation
#define DVDT_TAU_S 0.08f
#define MAG_FULL_G 0.05f           // | |a| - 1 g | up to this: full weight, zero weight at MAG_ZERO_G
#define MAG_ZERO_G 0.15f
#define HF_TAU_S 0.3f              // high-frequency accel energy (bumps, vibration)
#define HF_LP_TAU_S 0.4f
#define HF_FULL_G 0.10f            // rms below: full weight, zero weight at HF_ZERO_G (sustained vibration)
#define HF_ZERO_G 0.40f
#define INNOV_FULL 0.03f           // |a_n x g| (sin of the angle between the gyro-propagated and the measured
#define INNOV_ZERO 0.12f           // gravity): full weight below ~1.7 deg, none above ~7 deg
#define STARVE_RELAX_S 2.0f        // innovation limits widen after this long without accepted windows
#define STARVE_MAX_SCALE 6.0f
#define JOLT_STEP_G 0.6f           // window-to-window change of the compensated accel vector
#define JOLT_MAG_G 2.0f
#define JOLT_HOLD_S 0.15f          // accelerometer ignored this long after a jolt

static float clampf(float x, float lo, float hi) {
    return x < lo ? lo : (x > hi ? hi : x);
}

static float clamp_abs(float x, float lim) {
    return clampf(x, -lim, lim);
}

static float ramp(float x, float full, float zero) {  // 1 at x <= full, 0 at x >= zero
    return clampf((zero - x) / (zero - full), 0.0f, 1.0f);
}

void attitude_reset(attitude_t *a) {
    *a = (attitude_t){0};
}

// Body FLU to local FLU. The gravity vector is the third row of the rotation matrix.
static void refresh_up(attitude_t *a) {
    const float w = a->q[0], x = a->q[1], y = a->q[2], z = a->q[3];
    a->gx = 2.0f * (x * z - w * y);
    a->gy = 2.0f * (y * z + w * x);
    a->gz = 1.0f - 2.0f * (x * x + y * y);
}

static void publish(attitude_t *a) {
    a->roll_rad = atan2f(a->gy, a->gz);
    a->pitch_rad = atan2f(-a->gx, sqrtf(a->gy * a->gy + a->gz * a->gz));
}

static void init_from(attitude_t *a, float x, float y, float z, bool keep_bias) {
    const float bx = a->bx, by = a->by;
    attitude_reset(a);
    if (keep_bias) {
        a->bx = bx;
        a->by = by;
    }
    const float n = sqrtf(x * x + y * y + z * z);
    if (n < 0.3f) {
        return;  // weightless or no data: stay invalid
    }
    a->valid = true;
    // Shortest rotation taking the measured body up to world up. Around the
    // antipode, use the other well-conditioned construction (start at half a roll).
    const float ux = x / n, uy = y / n, uz = z / n;
    if (uz >= 0.0f) {
        const float w = sqrtf(0.5f * (1.0f + uz));
        a->q[0] = w;
        a->q[1] = 0.5f * uy / w;
        a->q[2] = -0.5f * ux / w;
    } else {
        const float qx = sqrtf(0.5f * (1.0f - uz));
        a->q[0] = 0.5f * uy / qx;
        a->q[1] = qx;
        a->q[3] = 0.5f * ux / qx;
    }
    refresh_up(a);
    a->lp_x = a->prev_x = x;
    a->lp_y = a->prev_y = y;
    a->lp_z = a->prev_z = z;
    publish(a);
    a->raw_roll_rad = a->roll_rad;
    a->raw_pitch_rad = a->pitch_rad;
    a->weight = 1.0f;
}

void attitude_step(attitude_t *a, const attitude_in_t *in) {
    const float dt = in->dt_s;
    if (!(dt > 0.0f && dt <= ATT_MAX_DT_S)) {
        init_from(a, in->ax_g, in->ay_g, in->az_g, true);
        return;
    }
    // Accelerometer-only tilt of this window (debug, what the old ATTITUDE showed).
    a->raw_roll_rad = atan2f(in->ay_g, in->az_g);
    a->raw_pitch_rad = atan2f(-in->ax_g, sqrtf(in->ay_g * in->ay_g + in->az_g * in->az_g));
    // Linear acceleration from the wheels: forward dv/dt and centripetal v*w.
    float v = 0.0f;
    if (in->v_valid) {
        v = in->v_mps;
    }
    const float prev_v = a->v_f;
    a->v_f += dt / (V_TAU_S + dt) * (v - a->v_f);
    a->dvdt += dt / (DVDT_TAU_S + dt) * ((a->v_f - prev_v) / dt - a->dvdt);
    const float cx = in->ax_g - a->dvdt * (1.0f / ATT_G_MPS2);
    const float cy = in->ay_g - a->v_f * in->gz_rps * (1.0f / ATT_G_MPS2);
    const float cz = in->az_g;
    if (!a->valid) {
        // Start from the compensated direction with the speed already tracked (no ramp-up error).
        const float v0 = v;
        init_from(a, in->ax_g, in->ay_g - v0 * in->gz_rps * (1.0f / ATT_G_MPS2), cz, true);
        a->v_f = v0;
        return;
    }
    const float mag = sqrtf(cx * cx + cy * cy + cz * cz);
    // Gate: |a| near 1 g, little high-frequency energy, no jolt.
    const float dx = cx - a->lp_x, dy = cy - a->lp_y, dz = cz - a->lp_z;
    a->lp_x += dt / (HF_LP_TAU_S + dt) * dx;
    a->lp_y += dt / (HF_LP_TAU_S + dt) * dy;
    a->lp_z += dt / (HF_LP_TAU_S + dt) * dz;
    a->hf2 += dt / (HF_TAU_S + dt) * ((dx * dx + dy * dy + dz * dz) - a->hf2);
    const float sx = cx - a->prev_x, sy = cy - a->prev_y, sz = cz - a->prev_z;
    a->prev_x = cx;
    a->prev_y = cy;
    a->prev_z = cz;
    if (sx * sx + sy * sy + sz * sz > JOLT_STEP_G * JOLT_STEP_G || mag > JOLT_MAG_G) {
        a->jolt_s = JOLT_HOLD_S;
    } else if (a->jolt_s > 0.0f) {
        a->jolt_s -= dt;
    }
    float w = ramp(fabsf(mag - 1.0f), MAG_FULL_G, MAG_ZERO_G) * ramp(sqrtf(a->hf2), HF_FULL_G, HF_ZERO_G);
    float mx = 0.0f, my = 0.0f, mz = 0.0f, ex = 0.0f, ey = 0.0f, ez = 0.0f;
    if (a->jolt_s > 0.0f || mag < 0.3f) {
        w = 0.0f;
    } else {
        // Innovation gate: a window whose gravity direction disagrees with the gyro-propagated one
        // (a bump, a kick) is skipped; real tilts agree because the gyro already carries them.
        const float inv = 1.0f / mag;
        mx = cx * inv;
        my = cy * inv;
        mz = cz * inv;
        ex = my * a->gz - mz * a->gy;  // e = a_n x g, magnitude = sin(angle)
        ey = mz * a->gx - mx * a->gz;
        ez = mx * a->gy - my * a->gx;
        const float scale = 1.0f + clampf(a->starve_s - STARVE_RELAX_S, 0.0f, STARVE_MAX_SCALE - 1.0f);
        w *= ramp(sqrtf(ex * ex + ey * ey + ez * ez), INNOV_FULL * scale, INNOV_ZERO * scale);
    }
    if (w > 0.3f) {
        a->starve_s = 0.0f;
    } else {
        a->starve_s += dt;
    }
    a->weight = w;
    // Bias at rest: the raw gyro x/y is the bias.
    if (in->still && fabsf(in->gx_rps - a->bx) < STILL_GYRO_RPS && fabsf(in->gy_rps - a->by) < STILL_GYRO_RPS) {
        const float k = dt / (STILL_BIAS_TAU_S + dt);
        a->bx = clamp_abs(a->bx + k * (in->gx_rps - a->bx), BIAS_CLAMP_RPS);
        a->by = clamp_abs(a->by + k * (in->gy_rps - a->by), BIAS_CLAMP_RPS);
    }
    a->age_s += dt;
    const float boost = a->age_s < SETTLE_S ? SETTLE_GAIN : 1.0f;
    const float k = w * KP_PER_S * boost;
    const float ki = w * KI_PER_S2 * boost;
    a->bx = clamp_abs(a->bx - ki * ex * dt, BIAS_CLAMP_RPS);
    a->by = clamp_abs(a->by - ki * ey * dt, BIAS_CLAMP_RPS);
    const float wx = in->gx_rps - a->bx + k * ex;
    const float wy = in->gy_rps - a->by + k * ey;
    const float wz = in->gz_rps + k * ez;
    // dq/dt = q * (0, body rate) / 2. Integrate and renormalize every window.
    const float w0 = a->q[0], x0 = a->q[1], y0 = a->q[2], z0 = a->q[3];
    const float h = 0.5f * dt;
    const float qw = w0 - h * (x0 * wx + y0 * wy + z0 * wz);
    const float qx = x0 + h * (w0 * wx + y0 * wz - z0 * wy);
    const float qy = y0 + h * (w0 * wy + z0 * wx - x0 * wz);
    const float qz = z0 + h * (w0 * wz + x0 * wy - y0 * wx);
    const float inv = 1.0f / sqrtf(qw * qw + qx * qx + qy * qy + qz * qz);
    a->q[0] = qw * inv;
    a->q[1] = qx * inv;
    a->q[2] = qy * inv;
    a->q[3] = qz * inv;
    refresh_up(a);
    publish(a);
}

void attitude_align_heading(attitude_t *a, float heading, float dt) {
    // The projected heading is well-conditioned here. Fade the planar reference
    // out with tilt so handling, vertical pitch and inversion are carried by the gyro.
    if (!a->valid || a->gz <= 0.7f) {
        return;
    }
    const float w = a->q[0], x = a->q[1], y = a->q[2], z = a->q[3];
    const float fx = 1.0f - 2.0f * (y * y + z * z);
    const float fy = 2.0f * (x * y + w * z);
    const float c = cosf(heading), s = sinf(heading);
    const float error = atan2f(s * fx - c * fy, c * fx + s * fy);
    const float gain = clampf((a->gz - 0.7f) * 5.0f, 0.0f, 1.0f);
    const float delta = a->age_s == 0.0f && gain == 1.0f
        ? error : clamp_abs(12.0f * gain * error, 3.0f) * clampf(dt, 0.0f, ATT_MAX_DT_S);
    const float ch = cosf(0.5f * delta), sh = sinf(0.5f * delta);
    // Rotate about world up. This leaves the predicted gravity unchanged.
    a->q[0] = ch * w - sh * z;
    a->q[1] = ch * x - sh * y;
    a->q[2] = ch * y + sh * x;
    a->q[3] = ch * z + sh * w;
}

void attitude_quaternion(float roll, float pitch, float yaw_frd, float q[4]) {
    const float cr = cosf(0.5f * roll), sr = sinf(0.5f * roll);
    const float cp = cosf(0.5f * pitch), sp = sinf(0.5f * pitch);
    const float cy = cosf(0.5f * yaw_frd), sy = sinf(0.5f * yaw_frd);
    q[0] = cr * cp * cy + sr * sp * sy;
    q[1] = sr * cp * cy - cr * sp * sy;
    q[2] = cr * sp * cy + sr * cp * sy;
    q[3] = cr * cp * sy - sr * sp * cy;
}

void attitude_pose_advance(attitude_pose_t *p, float ds, float dx, float dy, float up_x) {
    if (up_x > 2.4e-4f || up_x < -2.4e-4f) {  // below this the correction is under 3e-8: stay exactly planar
        const float gx = clampf(up_x, -0.9f, 0.9f);  // 64 deg: beyond that the wheels are not on a floor
        const float shorten = sqrtf(1.0f - gx * gx) - 1.0f;
        p->corr_x_m += dx * shorten;
        p->corr_y_m += dy * shorten;
        p->z_m += ds * gx;
    }
    p->path_m += ds < 0.0f ? -ds : ds;
}
