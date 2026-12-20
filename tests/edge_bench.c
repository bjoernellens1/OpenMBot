/* SPDX-License-Identifier: MIT */
// Host wrapper of firmware/core/edge_logic.c for tests/test_edge.py (flat scalar API for ctypes) and the
// per-tick micro-benchmark.
#include <stdlib.h>
#include <time.h>

#include "edge_logic.h"

edge_t *eb_new(int enabled, int sensitivity) {
    edge_t *e = calloc(1, sizeof(*e));
    edge_set_policy(e, enabled != 0, (uint8_t)sensitivity);
    edge_reset(e);
    return e;
}

void eb_free(edge_t *e) { free(e); }

int eb_step(edge_t *e, long long now_us, int color_valid, const unsigned char *color, int pose_valid, float pitch,
            float rate, int accel_valid, float accel, int v_valid, float v, int driving, float cmd) {
    edge_in_t in = {.now_us = now_us, .color_valid = color_valid != 0, .pose_valid = pose_valid != 0,
        .pitch_rad = pitch, .pitch_rate_rps = rate, .accel_valid = accel_valid != 0, .accel_g = accel,
        .v_valid = v_valid != 0, .v_mps = v, .driving = driving != 0, .cmd_linear_mps = cmd};
    for (int i = 0; i < 4; ++i) {
        in.color[i] = color[i];
    }
    return (int)edge_step(e, &in);
}

int eb_blocked(const edge_t *e) { return edge_forward_blocked(e); }
int eb_armed(const edge_t *e) { return edge_armed(e); }
void eb_override(edge_t *e, long long until_us) { edge_override(e, until_us); }
void eb_counts(const edge_t *e, unsigned *out) { out[0] = e->n_pre; out[1] = e->n_at; out[2] = e->n_fall; }

// Mean nanoseconds of one edge_step with a moving robot on a floor (the control-tick cost).
double eb_bench_ns(long iterations) {
    edge_t *e = eb_new(1, EDGE_SENS_NORMAL);
    edge_in_t in = {.color_valid = true, .color = {70, 71, 69, 70}, .pose_valid = true, .accel_valid = true,
        .accel_g = 1.0f, .v_valid = true, .v_mps = 0.2f, .driving = true, .cmd_linear_mps = 0.2f};
    struct timespec a, b;
    clock_gettime(CLOCK_MONOTONIC, &a);
    for (long i = 0; i < iterations; ++i) {
        in.now_us = 10000LL * (i + 1);
        in.color[i & 3] = (unsigned char)(68 + (i & 7));
        in.pitch_rad = 0.001f * (float)(i & 3);
        (void)edge_step(e, &in);
    }
    clock_gettime(CLOCK_MONOTONIC, &b);
    free(e);
    return ((double)(b.tv_sec - a.tv_sec) * 1e9 + (double)(b.tv_nsec - a.tv_nsec)) / (double)iterations;
}
