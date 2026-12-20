#include "ball_policy_fp32.h"

#include <math.h>
#include <string.h>

static float clampf(float x, float lo, float hi) {
    if (x < lo) {
        return lo;
    }
    if (x > hi) {
        return hi;
    }
    return x;
}

static bool obs_to_array(const ball_policy_obs_t *obs, float out[BALL_POLICY_OBS_DIM]) {
    out[0] = obs->roll_rad;
    out[1] = obs->pitch_rad;
    out[2] = obs->roll_rate_rad_s;
    out[3] = obs->pitch_rate_rad_s;
    out[4] = obs->yaw_rate_rad_s;
    out[5] = obs->az_centered_mps2;
    out[6] = obs->wheel_mean_rad_s;
    out[7] = obs->wheel_diff_rad_s;
    out[8] = obs->wheel_accel_rad_s2;
    out[9] = obs->prev_common_duty;
    out[10] = obs->prev_diff_duty;
    for (size_t i = 0; i < BALL_POLICY_OBS_DIM; ++i) {
        if (!isfinite(out[i])) {
            return false;
        }
    }
    return true;
}

void ball_policy_reset(ball_policy_state_t *state) {
    if (state == NULL) {
        return;
    }
    memset(state, 0, sizeof(*state));
    state->contact_ema = 1.0f;
}

size_t ball_policy_input_dim(const ball_policy_model_t *model) {
    if (model == NULL || model->history_len == 0u || model->history_len > BALL_POLICY_MAX_HISTORY) {
        return 0u;
    }
    return (size_t)model->history_len * BALL_POLICY_OBS_DIM
           + (model->use_phase_features ? BALL_POLICY_PHASE_DIM : 0u);
}

size_t ball_policy_param_bytes(const ball_policy_model_t *model) {
    size_t in_dim = ball_policy_input_dim(model);
    if (in_dim == 0u || model->hidden_dim > BALL_POLICY_MAX_HIDDEN) {
        return 0u;
    }
    size_t floats = 0u;
    if (model->hidden_dim == 0u) {
        floats = BALL_POLICY_OUT_DIM * in_dim + BALL_POLICY_OUT_DIM;
    } else {
        size_t h = (size_t)model->hidden_dim;
        floats = h * in_dim + h + BALL_POLICY_OUT_DIM * h + BALL_POLICY_OUT_DIM;
    }
    return floats * sizeof(float);
}

size_t ball_policy_working_ram_bytes(void) {
    return sizeof(ball_policy_state_t);
}

bool ball_policy_step(
    ball_policy_state_t *state,
    const ball_policy_model_t *model,
    const ball_policy_obs_t *obs,
    float out_duty_lr[BALL_POLICY_OUT_DIM]
) {
    if (out_duty_lr == NULL) {
        return false;
    }
    out_duty_lr[0] = 0.0f;
    out_duty_lr[1] = 0.0f;

    if (state == NULL || model == NULL || obs == NULL) {
        return false;
    }
    size_t in_dim = ball_policy_input_dim(model);
    if (in_dim == 0u || model->hidden_dim > BALL_POLICY_MAX_HIDDEN || model->w1 == NULL || model->b1 == NULL) {
        return false;
    }
    if (model->hidden_dim > 0u && (model->w2 == NULL || model->b2 == NULL)) {
        return false;
    }

    float cur[BALL_POLICY_OBS_DIM];
    if (!obs_to_array(obs, cur)) {
        return false;
    }

    /* Push current onboard observation into fixed-size ring buffer. */
    if (state->filled == 0u) {
        for (size_t h = 0; h < BALL_POLICY_MAX_HISTORY; ++h) {
            memcpy(state->ring[h], cur, sizeof(cur));
        }
        state->head = 0u;
        state->filled = 1u;
    } else {
        state->head = (uint16_t)((state->head + 1u) % BALL_POLICY_MAX_HISTORY);
        memcpy(state->ring[state->head], cur, sizeof(cur));
        if (state->filled < BALL_POLICY_MAX_HISTORY) {
            state->filled++;
        }
    }

    /* Online bounce-phase (quadrature of az and d_az) and contact likelihood estimator. */
    float az = obs->az_centered_mps2;
    float d_az = az - state->last_az;
    state->last_az = az;
    state->az_rms_ema = 0.85f * state->az_rms_ema + 0.15f * (az * az);
    float norm_q = hypotf(az, d_az);
    float sin_phase = (norm_q > 1e-4f) ? (d_az / norm_q) : 0.0f;
    float cos_phase = (norm_q > 1e-4f) ? (az / norm_q) : 1.0f;
    /* Strong negative vertical acceleration (< -4 m/s^2) indicates unloading/near-liftoff. */
    float contact_inst = clampf((az + 6.0f) / 6.0f, 0.0f, 1.0f);
    state->contact_ema = 0.70f * state->contact_ema + 0.30f * contact_inst;

    /* Assemble chronological input vector [newest .. oldest, optional phase/contact]. */
    size_t pos = 0u;
    for (uint16_t k = 0; k < model->history_len; ++k) {
        uint16_t idx = (uint16_t)((state->head + BALL_POLICY_MAX_HISTORY - k) % BALL_POLICY_MAX_HISTORY);
        memcpy(&state->input_scratch[pos], state->ring[idx], sizeof(cur));
        pos += BALL_POLICY_OBS_DIM;
    }
    if (model->use_phase_features) {
        state->input_scratch[pos++] = sin_phase;
        state->input_scratch[pos++] = cos_phase;
        state->input_scratch[pos++] = state->contact_ema;
    }

    float raw_out[BALL_POLICY_OUT_DIM] = {0.0f, 0.0f};
    if (model->hidden_dim == 0u) {
        for (size_t o = 0; o < BALL_POLICY_OUT_DIM; ++o) {
            float acc = model->b1[o];
            const float *row = &model->w1[o * in_dim];
            for (size_t j = 0; j < in_dim; ++j) {
                acc += row[j] * state->input_scratch[j];
            }
            raw_out[o] = acc;
        }
    } else {
        size_t h_dim = (size_t)model->hidden_dim;
        for (size_t h = 0; h < h_dim; ++h) {
            float acc = model->b1[h];
            const float *row = &model->w1[h * in_dim];
            for (size_t j = 0; j < in_dim; ++j) {
                acc += row[j] * state->input_scratch[j];
            }
            state->hidden_scratch[h] = tanhf(acc);
        }
        for (size_t o = 0; o < BALL_POLICY_OUT_DIM; ++o) {
            float acc = model->b2[o];
            const float *row = &model->w2[o * h_dim];
            for (size_t h = 0; h < h_dim; ++h) {
                acc += row[h] * state->hidden_scratch[h];
            }
            raw_out[o] = acc;
        }
    }

    if (!isfinite(raw_out[0]) || !isfinite(raw_out[1])) {
        return false;
    }

    float cap = model->duty_cap;
    if (!isfinite(cap) || cap <= 0.0f) {
        cap = BALL_POLICY_STOCK_DUTY_CAP;
    }
    if (cap > BALL_POLICY_STOCK_DUTY_CAP) {
        cap = BALL_POLICY_STOCK_DUTY_CAP;
    }

    /* Output convention: raw_out = (common, differential) -> left/right duties. */
    float common = clampf(raw_out[0], -cap, cap);
    float diff = clampf(raw_out[1], -cap, cap);
    out_duty_lr[0] = clampf(common - diff, -cap, cap);
    out_duty_lr[1] = clampf(common + diff, -cap, cap);
    return true;
}
