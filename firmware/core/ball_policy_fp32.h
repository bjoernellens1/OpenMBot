/* Native C99 FP32 ball-balance student inference kernel for ESP32 LX6 (B5).
 *
 * Fixed-size, zero-heap, fail-closed inference using timestamped onboard
 * signals and a 20-200 ms observation ring buffer (1-10 ticks at 50 Hz),
 * plus lightweight online bounce-phase and contact-state estimation.
 *
 * Strictly enforces the 23% stock duty cap. Simulation/disarmed profiling
 * target only; does not authorize physical motor actuation.
 */
#ifndef OPENMBOT_BALL_POLICY_FP32_H
#define OPENMBOT_BALL_POLICY_FP32_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define BALL_POLICY_OBS_DIM 11u
#define BALL_POLICY_PHASE_DIM 3u /* sin_phase, cos_phase, contact_likelihood */
#define BALL_POLICY_MAX_HISTORY 10u /* 200 ms at 50 Hz */
#define BALL_POLICY_MAX_INPUT (BALL_POLICY_MAX_HISTORY * BALL_POLICY_OBS_DIM + BALL_POLICY_PHASE_DIM)
#define BALL_POLICY_MAX_HIDDEN 24u
#define BALL_POLICY_OUT_DIM 2u
#define BALL_POLICY_STOCK_DUTY_CAP 0.23f
#define BALL_POLICY_BUDGET_PARAM_BYTES 16384u
#define BALL_POLICY_BUDGET_RAM_BYTES 8192u

typedef struct {
    float roll_rad;
    float pitch_rad;
    float roll_rate_rad_s;
    float pitch_rate_rad_s;
    float yaw_rate_rad_s;
    float az_centered_mps2;
    float wheel_mean_rad_s;
    float wheel_diff_rad_s;
    float wheel_accel_rad_s2;
    float prev_common_duty;
    float prev_diff_duty;
} ball_policy_obs_t;

typedef struct {
    uint16_t history_len;       /* 1..BALL_POLICY_MAX_HISTORY (20..200 ms at 50 Hz) */
    uint16_t hidden_dim;        /* 0 for linear/symbolic direct map, else 1..BALL_POLICY_MAX_HIDDEN */
    uint8_t use_phase_features; /* 0 or 1: append [sin_phase, cos_phase, contact_likelihood] */
    float duty_cap;             /* clamped to <= BALL_POLICY_STOCK_DUTY_CAP */
    const float *w1;            /* [hidden_dim * input_dim] if hidden_dim > 0 else [2 * input_dim] */
    const float *b1;            /* [hidden_dim] if hidden_dim > 0 else [2] */
    const float *w2;            /* [2 * hidden_dim] if hidden_dim > 0 else NULL */
    const float *b2;            /* [2] if hidden_dim > 0 else NULL */
} ball_policy_model_t;

typedef struct {
    float ring[BALL_POLICY_MAX_HISTORY][BALL_POLICY_OBS_DIM];
    float input_scratch[BALL_POLICY_MAX_INPUT];
    float hidden_scratch[BALL_POLICY_MAX_HIDDEN];
    float last_az;
    float az_rms_ema;
    float contact_ema;
    uint16_t head;
    uint16_t filled;
} ball_policy_state_t;

void ball_policy_reset(ball_policy_state_t *state);

/* Returns true if output is valid; returns false and zeros duties on NaN/Inf or bad model. */
bool ball_policy_step(
    ball_policy_state_t *state,
    const ball_policy_model_t *model,
    const ball_policy_obs_t *obs,
    float out_duty_lr[BALL_POLICY_OUT_DIM]
);

size_t ball_policy_input_dim(const ball_policy_model_t *model);
size_t ball_policy_param_bytes(const ball_policy_model_t *model);
size_t ball_policy_working_ram_bytes(void);

#ifdef __cplusplus
}
#endif

#endif /* OPENMBOT_BALL_POLICY_FP32_H */
