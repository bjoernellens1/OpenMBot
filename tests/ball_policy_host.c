#define _POSIX_C_SOURCE 199309L
#include "ball_policy_fp32.h"

#include <time.h>

double ball_policy_bench_ns(const ball_policy_model_t *model, long iterations) {
    ball_policy_state_t st;
    ball_policy_reset(&st);
    ball_policy_obs_t obs = {
        0.04f, -0.03f, 0.12f, -0.08f, 0.02f, 0.85f, 1.2f, -0.3f, 2.5f, 0.05f, -0.02f
    };
    float out[2] = {0.0f, 0.0f};
    struct timespec t0, t1;
    clock_gettime(CLOCK_MONOTONIC, &t0);
    for (long i = 0; i < iterations; ++i) {
        obs.az_centered_mps2 = (i & 1) ? 0.85f : -0.65f;
        ball_policy_step(&st, model, &obs, out);
    }
    clock_gettime(CLOCK_MONOTONIC, &t1);
    double ns = (double)(t1.tv_sec - t0.tv_sec) * 1e9 + (double)(t1.tv_nsec - t0.tv_nsec);
    return ns / (double)(iterations > 0 ? iterations : 1);
}
