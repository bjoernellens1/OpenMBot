/* Auto-generated B5 native C99 sparse symbolic student law (simulation/disarmed replay only). */
#include <math.h>
#include <stdbool.h>
#include "ball_policy_fp32.h"

static inline float ball_symbolic_student_clampf(float x, float lo, float hi) {
    return (x < lo) ? lo : ((x > hi) ? hi : x);
}

static inline bool ball_symbolic_student_step(
    const ball_policy_obs_t *obs,
    float out_duty_lr[BALL_POLICY_OUT_DIM]
) {
    if (out_duty_lr == NULL) {
        return false;
    }
    out_duty_lr[0] = 0.0f;
    out_duty_lr[1] = 0.0f;
    if (obs == NULL) {
        return false;
    }
    const float roll = obs->roll_rad;
    const float pitch = obs->pitch_rad;
    const float gx = obs->roll_rate_rad_s;
    const float gy = obs->pitch_rate_rad_s;
    const float gz = obs->yaw_rate_rad_s;
    const float az = obs->az_centered_mps2;
    const float w_mean = obs->wheel_mean_rad_s;
    const float w_diff = obs->wheel_diff_rad_s;
    const float w_acc = obs->wheel_accel_rad_s2;
    const float prev_common = obs->prev_common_duty;
    const float prev_diff = obs->prev_diff_duty;
    if (!isfinite(roll) || !isfinite(pitch) || !isfinite(gx) || !isfinite(gy) ||
        !isfinite(gz) || !isfinite(az) || !isfinite(w_mean) || !isfinite(w_diff) ||
        !isfinite(w_acc) || !isfinite(prev_common) || !isfinite(prev_diff)) {
        return false;
    }
    (void)roll; (void)pitch; (void)gx; (void)gy; (void)gz; (void)az;
    (void)w_mean; (void)w_diff; (void)w_acc; (void)prev_common; (void)prev_diff;
    const float common_raw = (-1.8585187e-03f * 1.0f) + (2.3204994e-03f * (az)) + (9.8917189e-05f * (w_acc)) + (6.5442032e-01f * (prev_common)) + (-3.5575327e-01f * (prev_diff)) + (1.8600060e-02f * (az*pitch));
    const float diff_raw = (1.6934285e-02f * (roll)) + (-6.0460134e-04f * (w_mean)) + (1.7831416e-01f * (prev_common)) + (1.1359555e+00f * (prev_diff)) + (2.9829987e-03f * (az*roll)) + (-6.3878037e-03f * (az*pitch));
    if (!isfinite(common_raw) || !isfinite(diff_raw)) {
        return false;
    }
    const float cap = BALL_POLICY_STOCK_DUTY_CAP;
    const float common = ball_symbolic_student_clampf(common_raw, -cap, cap);
    const float diff = ball_symbolic_student_clampf(diff_raw, -cap, cap);
    out_duty_lr[0] = ball_symbolic_student_clampf(common - diff, -cap, cap);
    out_duty_lr[1] = ball_symbolic_student_clampf(common + diff, -cap, cap);
    return true;
}
