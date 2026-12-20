#define _POSIX_C_SOURCE 199309L
#include "impact_h0_fp32.h"
#include "impact_h0_weights_default.h"

#include <time.h>

const impact_h04_weights_t *impact_h04_host_default_weights(void) {
    return &IMPACT_H04_DEFAULT_WEIGHTS;
}

const impact_h04_model_t *impact_h04_host_default_model(void) {
    return &IMPACT_H04_DEFAULT_MODEL;
}

double impact_h0_bench_trigger_ns(long iterations) {
    impact_h0_state_t st;
    impact_h0_reset(&st);
    impact_h0_trigger_config_t cfg;
    impact_h0_default_trigger_config(&cfg);

    impact_h0_sample_t sample = {
        {0.15f, -0.05f, 9.80665f},
        {0.01f, -0.02f, 0.05f},
        {0.0f, 0.0f, 1.0f},
        0.30f, 0.0f, 0.29f, 0.01f,
        {0.002f, 0.001f, 0.001f, 0.004f},
        1u, 1u, 1u, 0u
    };

    volatile uint32_t sink = 0u;
    struct timespec t0, t1;
    clock_gettime(CLOCK_MONOTONIC, &t0);
    for (long i = 0; i < iterations; ++i) {
        impact_h0_trigger_reason_t reason = IMPACT_TRIGGER_NONE;
        sample.accel_imu[0] = (i & 1) ? 0.15f : -0.10f;
        bool fired = impact_h0_check_trigger(&st, &sample, &cfg, &reason);
        sink += (uint32_t)fired + (uint32_t)reason;
    }
    clock_gettime(CLOCK_MONOTONIC, &t1);
    (void)sink;
    double ns = (double)(t1.tv_sec - t0.tv_sec) * 1e9 + (double)(t1.tv_nsec - t0.tv_nsec);
    return ns / (double)(iterations > 0 ? iterations : 1);
}

double impact_h0_bench_estimate_ns(const impact_h0_model_t *model, long iterations) {
    impact_h0_state_t st;
    impact_h0_reset(&st);
    impact_h0_trigger_config_t cfg;
    impact_h0_default_trigger_config(&cfg);

    /* Populate a realistic 40-frame front-impact window (200 ms @ 200 Hz). */
    for (uint16_t k = 0; k < IMPACT_H0_RING_LEN; ++k) {
        impact_h0_sample_t s = {
            {0.0f, 0.0f, 9.80665f},
            {0.0f, 0.0f, 0.0f},
            {0.0f, 0.0f, 1.0f},
            0.35f, 0.0f, 0.35f, 0.0f,
            {0.001f, 0.001f, 0.001f, 0.003f},
            1u, 1u, 1u, 0u
        };
        if (k >= 20u && k <= 23u) {
            s.accel_imu[0] = -24.0f;
            s.gyro[1] = -0.35f * (float)(k - 19u);
            s.wheel_v_mps = 0.35f - 0.08f * (float)(k - 19u);
            s.acoustic_bands[0] = 0.15f;
            s.acoustic_bands[1] = 0.25f;
            s.acoustic_bands[2] = 0.45f;
            s.acoustic_bands[3] = 0.85f;
        } else if (k > 23u) {
            s.wheel_v_mps = 0.03f;
        }
        impact_h0_check_trigger(&st, &s, &cfg, NULL);
    }

    impact_h0_estimate_out_t out;
    volatile float sink = 0.0f;
    struct timespec t0, t1;
    clock_gettime(CLOCK_MONOTONIC, &t0);
    for (long i = 0; i < iterations; ++i) {
        impact_h0_estimate(&st, model, NULL, NULL, 0u, &out);
        sink += out.hypothesis_probs[0] + out.contact_point_m[0];
    }
    clock_gettime(CLOCK_MONOTONIC, &t1);
    (void)sink;
    double ns = (double)(t1.tv_sec - t0.tv_sec) * 1e9 + (double)(t1.tv_nsec - t0.tv_nsec);
    return ns / (double)(iterations > 0 ? iterations : 1);
}

double impact_h04_bench_estimate_ns(const impact_h04_model_t *model, long iterations) {
    impact_h0_state_t st;
    impact_h0_reset(&st);
    impact_h0_trigger_config_t cfg;
    impact_h0_default_trigger_config(&cfg);

    for (uint16_t k = 0; k < IMPACT_H0_RING_LEN; ++k) {
        impact_h0_sample_t s = {
            {0.0f, 0.0f, 9.80665f},
            {0.0f, 0.0f, 0.0f},
            {0.0f, 0.0f, 1.0f},
            0.35f, 0.0f, 0.35f, 0.0f,
            {0.0f, 0.0f, 0.0f, 0.0f},
            1u, 1u, 0u, 0u
        };
        if (k >= 20u && k <= 23u) {
            s.accel_imu[0] = -24.0f;
            s.gyro[1] = -0.35f * (float)(k - 19u);
            s.wheel_v_mps = 0.35f - 0.08f * (float)(k - 19u);
        } else if (k > 23u) {
            s.wheel_v_mps = 0.03f;
        }
        impact_h0_check_trigger(&st, &s, &cfg, NULL);
    }

    impact_h0_result_t out;
    volatile float sink = 0.0f;
    struct timespec t0, t1;
    clock_gettime(CLOCK_MONOTONIC, &t0);
    for (long i = 0; i < iterations; ++i) {
        impact_h04_estimate(&st, model, NULL, 0u, &out);
        sink += out.hypothesis_probs[0] + out.contact_point_m[0];
    }
    clock_gettime(CLOCK_MONOTONIC, &t1);
    (void)sink;
    double ns = (double)(t1.tv_sec - t0.tv_sec) * 1e9 + (double)(t1.tv_nsec - t0.tv_nsec);
    return ns / (double)(iterations > 0 ? iterations : 1);
}
