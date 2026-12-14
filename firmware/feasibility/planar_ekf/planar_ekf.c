/* SPDX-License-Identifier: MIT */
#include "planar_ekf.h"

#include <math.h>
#include <string.h>

static const float initial_variance[EKF_N] = {
    0.0025f, 0.0025f, 0.0025f, 0.04f, 0.0004f,
};

static float radians_wrap(float angle) {
    return atan2f(sinf(angle), cosf(angle));
}

static void reset_transform(planar_ekf_t *ekf) {
    memset(ekf->transform, 0, sizeof(ekf->transform));
    for (size_t i = 0; i < EKF_N; ++i) {
        ekf->transform[i][i] = 1.0f;
    }
}

static void transform_covariance(planar_ekf_t *ekf) {
    // Keep the first product in scratch so no input covariance is overwritten early.
    for (size_t i = 0; i < EKF_N; ++i) {
        for (size_t j = 0; j < EKF_N; ++j) {
            float value = 0.0f;
            for (size_t k = 0; k < EKF_N; ++k) {
                value += ekf->transform[i][k] * ekf->p[k][j];
            }
            ekf->scratch[i][j] = value;
        }
    }
    for (size_t i = 0; i < EKF_N; ++i) {
        for (size_t j = 0; j < EKF_N; ++j) {
            float value = 0.0f;
            for (size_t k = 0; k < EKF_N; ++k) {
                value += ekf->scratch[i][k] * ekf->transform[j][k];
            }
            ekf->p[i][j] = value;
        }
    }
}

static void predict(planar_ekf_t *ekf, uint64_t interval_us) {
    const float dt = (float)interval_us * 1.0e-6f;
    float rate = 0.0f;
    if (ekf->wheel_us != UINT64_MAX && ekf->time_us - ekf->wheel_us <= 120000) {
        rate = ekf->wheel_rate;
    }
    if (ekf->gyro_available) {
        rate = ekf->gyro - ekf->state[EKF_BIAS];
        ekf->gyro_integral += ekf->gyro * dt;
        ekf->gyro_window_us += interval_us;
    }

    const float turn = rate * dt;
    const float heading = ekf->state[EKF_HEADING] + 0.5f * turn;
    const float sine = sinf(heading);
    const float cosine = cosf(heading);
    const float travel = ekf->state[EKF_SPEED] * dt;

    ekf->state[EKF_X] += travel * cosine;
    ekf->state[EKF_Y] += travel * sine;
    ekf->state[EKF_HEADING] = radians_wrap(ekf->state[EKF_HEADING] + turn);
    reset_transform(ekf);
    ekf->transform[EKF_X][EKF_HEADING] = -travel * sine;
    ekf->transform[EKF_Y][EKF_HEADING] = travel * cosine;
    ekf->transform[EKF_X][EKF_SPEED] = dt * cosine;
    ekf->transform[EKF_Y][EKF_SPEED] = dt * sine;
    if (ekf->gyro_available) {
        ekf->transform[EKF_HEADING][EKF_BIAS] = -dt;
        ekf->transform[EKF_X][EKF_BIAS] = -ekf->transform[EKF_X][EKF_HEADING] * dt * 0.5f;
        ekf->transform[EKF_Y][EKF_BIAS] = -ekf->transform[EKF_Y][EKF_HEADING] * dt * 0.5f;
    }

    transform_covariance(ekf);
    const float process_noise[EKF_N] = {
        0.0001f, 0.0001f, ekf->gyro_available ? 0.0009f : 0.04f, 0.22f, 0.00004f,
    };
    for (size_t i = 0; i < EKF_N; ++i) {
        ekf->p[i][i] += process_noise[i] * dt;
    }
}

static bool correct(planar_ekf_t *ekf, size_t count, const float observed[2],
                    const float noise[2][2], float gate) {
    // The observation selects speed and optionally bias. Solve the 1x1 or 2x2 innovation system.
    float inverse[2][2] = {{0}};
    const float speed_var = ekf->p[EKF_SPEED][EKF_SPEED] + noise[0][0];
    if (count == 1) {
        inverse[0][0] = 1.0f / speed_var;
    } else {
        const float cross = ekf->p[EKF_SPEED][EKF_BIAS] + noise[0][1];
        const float bias_var = ekf->p[EKF_BIAS][EKF_BIAS] + noise[1][1];
        const float determinant = speed_var * bias_var - cross * cross;
        if (!(determinant > 0.0f)) {
            return false;
        }
        inverse[0][0] = bias_var / determinant;
        inverse[0][1] = -cross / determinant;
        inverse[1][0] = inverse[0][1];
        inverse[1][1] = speed_var / determinant;
    }

    float innovation[2] = {observed[0] - ekf->state[EKF_SPEED], 0.0f};
    if (count == 2) {
        innovation[1] = observed[1] - ekf->state[EKF_BIAS];
    }
    float nis = 0.0f;
    for (size_t i = 0; i < count; ++i) {
        for (size_t j = 0; j < count; ++j) {
            nis += innovation[i] * inverse[i][j] * innovation[j];
        }
    }
    if (!(nis <= gate)) {
        return false;
    }

    float gain[EKF_N][2] = {{0}};
    reset_transform(ekf);
    for (size_t i = 0; i < EKF_N; ++i) {
        for (size_t j = 0; j < count; ++j) {
            for (size_t k = 0; k < count; ++k) {
                gain[i][j] += ekf->p[i][EKF_SPEED + k] * inverse[k][j];
            }
            ekf->state[i] += gain[i][j] * innovation[j];
            ekf->transform[i][EKF_SPEED + j] -= gain[i][j];
        }
    }
    ekf->state[EKF_HEADING] = radians_wrap(ekf->state[EKF_HEADING]);
    // Joseph correction retains the gain-weighted measurement variance.
    transform_covariance(ekf);
    for (size_t i = 0; i < EKF_N; ++i) {
        for (size_t j = 0; j < EKF_N; ++j) {
            for (size_t k = 0; k < count; ++k) {
                for (size_t l = 0; l < count; ++l) {
                    ekf->p[i][j] += gain[i][k] * noise[k][l] * gain[j][l];
                }
            }
        }
    }
    return true;
}

static int32_t encoder_delta(int32_t current, int32_t previous) {
    // The shield angles advance modulo 2^32, with less than half the counter
    // range between usable samples. Convert the result without narrowing
    // an out-of-range unsigned value to signed.
    const uint32_t delta = (uint32_t)current - (uint32_t)previous;
    return delta <= INT32_MAX ? (int32_t)delta : (int32_t)((int64_t)delta - (INT64_C(1) << 32));
}

static uint32_t observe_wheels(planar_ekf_t *ekf, const ekf_sample_t *sample) {
    const uint64_t previous_us = ekf->wheel_us;
    const int32_t left_delta = encoder_delta(sample->left_deg, ekf->left_deg);
    const int32_t right_delta = encoder_delta(sample->right_deg, ekf->right_deg);
    const float gyro_integral = ekf->gyro_integral;
    const uint64_t gyro_window_us = ekf->gyro_window_us;
    ekf->wheel_us = sample->time_us;
    ekf->left_deg = sample->left_deg;
    ekf->right_deg = sample->right_deg;
    ekf->gyro_integral = 0.0f;
    ekf->gyro_window_us = 0;
    if (previous_us == UINT64_MAX) {
        return EKF_BASELINE;
    }
    const uint64_t interval_us = sample->time_us - previous_us;
    if (interval_us > 160000) {
        ekf->wheel_rate = 0.0f;
        return EKF_GAP;
    }
    const float elapsed = (float)interval_us * 1.0e-6f;
    const float left_scale = ekf->calibration.left_metres_per_degree / elapsed;
    const float right_scale = ekf->calibration.right_metres_per_degree / elapsed;
    const float track = ekf->calibration.track_m;
    const float left = (float)left_delta * left_scale;
    const float right = (float)right_delta * right_scale;
    const float speed = (left + right) * 0.5f;
    const float turn_rate = (right - left) / track;
    const bool have_gyro_interval = gyro_window_us == interval_us;

    // Difference of two independent quantized encoder angles. Keep the
    // speed and yaw cross term when it is a joint observation.
    const float left_var = left_scale * left_scale / 6.0f;
    const float right_var = right_scale * right_scale / 6.0f;
    const float speed_var = (left_var + right_var) * 0.25f + 0.000144f;
    const float cross = (left_var - right_var) / (2.0f * track);
    const float noise[2][2] = {
        {speed_var, cross}, {cross, (left_var + right_var) / (track * track) + 0.000225f},
    };
    const float observed[2] = {speed, gyro_integral / elapsed - turn_rate};
    if (have_gyro_interval && correct(ekf, 2, observed, noise, 9.21f)) {
        ekf->wheel_rate = turn_rate;
        ekf->admitted_us = sample->time_us;
        return EKF_JOINT;
    }
    // A speed-only update after joint rejection must not admit wheel yaw.
    ekf->wheel_rate = 0.0f;
    if (correct(ekf, 1, observed, noise, 6.63f)) {
        if (!have_gyro_interval) {
            ekf->wheel_rate = turn_rate;
        }
        ekf->admitted_us = sample->time_us;
        return EKF_SPEED_ONLY;
    }
    return EKF_REJECTED;
}

void planar_ekf_init(planar_ekf_t *ekf, const ekf_calibration_t *calibration) {
    memset(ekf, 0, sizeof(*ekf));
    ekf->calibration = *calibration;
    ekf->state[EKF_BIAS] = calibration->initial_bias_rps;
    ekf->time_us = UINT64_MAX;
    ekf->wheel_us = UINT64_MAX;
    ekf->admitted_us = UINT64_MAX;
    ekf->gyro_us = UINT64_MAX;
    for (size_t i = 0; i < EKF_N; ++i) {
        ekf->p[i][i] = initial_variance[i];
    }
}

static uint64_t age(uint64_t now, uint64_t last) {
    return last == UINT64_MAX ? UINT64_MAX : now - last;
}

bool planar_ekf_update(planar_ekf_t *ekf, const ekf_sample_t *sample, ekf_output_t *output) {
    const uint64_t now = sample->time_us;
    if (now == UINT64_MAX || (ekf->time_us != UINT64_MAX && now <= ekf->time_us)) {
        return false;
    }
    if (ekf->time_us != UINT64_MAX) {
        predict(ekf, now - ekf->time_us);
    }
    ekf->time_us = now;
    uint32_t wheel_update = EKF_NONE;
    if (sample->available & EKF_WHEELS) {
        wheel_update = observe_wheels(ekf, sample);
    }
    ekf->gyro_available = (sample->available & EKF_GYRO) != 0;
    if (ekf->gyro_available) {
        ekf->gyro = (float)sample->gyro_urad_s * (1.0e-6f * ekf->calibration.gyro_scale);
        ekf->gyro_us = now;
    }
    for (size_t i = 0; i < EKF_N; ++i) {
        if (!isfinite(ekf->state[i]) || !(ekf->p[i][i] >= 0.0f)) {
            return false;
        }
        for (size_t j = 0; j <= i; ++j) {
            const float symmetric = 0.5f * (ekf->p[i][j] + ekf->p[j][i]);
            if (!isfinite(symmetric)) {
                return false;
            }
            ekf->p[i][j] = symmetric;
            ekf->p[j][i] = symmetric;
        }
    }
    memcpy(output->state, ekf->state, sizeof(output->state));
    memcpy(output->covariance, ekf->p, sizeof(output->covariance));
    output->wheel_age_us = age(now, ekf->wheel_us);
    output->admitted_wheel_age_us = age(now, ekf->admitted_us);
    output->gyro_age_us = age(now, ekf->gyro_us);
    output->wheel_update = wheel_update;
    return true;
}
