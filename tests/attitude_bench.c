// Micro-benchmark of attitude_step (host): mean ns per window over a bumpy synthetic input.
#include <stdio.h>
#include <time.h>

#include "attitude_logic.h"

double attitude_bench_ns(long n) {
    attitude_t a;
    attitude_reset(&a);
    attitude_in_t in = {.dt_s = 0.025f, .az_g = 1.0f, .v_valid = true, .v_mps = 0.3f};
    struct timespec t0, t1;
    clock_gettime(CLOCK_MONOTONIC, &t0);
    for (long i = 0; i < n; ++i) {
        const float s = (float)(i % 17) * 0.01f;
        in.ax_g = 0.05f * s;
        in.ay_g = 0.04f - s * 0.1f;
        in.az_g = 1.0f + (i % 5 == 0 ? 0.4f : 0.0f);
        in.gx_rps = 0.01f * s;
        in.gz_rps = 0.5f;
        in.v_mps = 0.3f + 0.01f * s;
        attitude_step(&a, &in);
    }
    clock_gettime(CLOCK_MONOTONIC, &t1);
    volatile float sink = a.roll_rad + a.pitch_rad;
    (void)sink;
    return ((t1.tv_sec - t0.tv_sec) * 1e9 + (t1.tv_nsec - t0.tv_nsec)) / (double)n;
}
