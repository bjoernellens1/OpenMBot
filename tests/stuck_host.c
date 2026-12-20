/* SPDX-License-Identifier: MIT */
// Host harness for firmware/core/stuck_logic.c (compiled by tests/test_stuck.py and scripts/stuck_eval.py).
#include <stdint.h>
#include <time.h>

#include "stuck_logic.h"

static stuck_t det;

void st_reset(void) {
    stuck_reset(&det);
}

int st_step(float dt, float dl, float dr, int gyro_ok, float gyro, int slip, int accel_ok, float ax, float ay,
    float az, int sonar_new, float sonar_m) {
    stuck_in_t in = {
        .dt_s = dt, .dl_m = dl, .dr_m = dr, .gyro_ok = gyro_ok != 0, .gyro_rps = gyro, .slip = slip != 0,
        .accel_ok = accel_ok != 0, .ax_g = ax, .ay_g = ay, .az_g = az, .sonar_new = sonar_new != 0,
        .sonar_m = sonar_m,
    };
    return (int)stuck_step(&det, &in);
}

// out: conf, lift_conf, evidence, vib_g, floor_g, ref_g, state_s, transitions
void st_out(float *out) {
    out[0] = det.conf;
    out[1] = det.lift_conf;
    out[2] = (float)det.evidence;
    out[3] = det.vib_g;
    out[4] = det.floor_g;
    out[5] = det.ref_g;
    out[6] = det.state_s;
    out[7] = (float)det.transitions;
}

int st_reaction(int state, long long held_us, int fresh, unsigned grace_ms, int enabled) {
    const stuck_policy_t policy = {.grace_ms = grace_ms, .enabled = enabled != 0};
    return stuck_reaction((stuck_state_t)state, held_us, fresh != 0, &policy);
}

// Step cost on a mixed synthetic stream (ns per call).
double st_bench(int n) {
    stuck_reset(&det);
    struct timespec a, b;
    int sink = 0;
    clock_gettime(CLOCK_MONOTONIC, &a);
    for (int i = 0; i < n; ++i) {
        const float t = (float)i * 0.02f;
        stuck_in_t in = {
            .dt_s = 0.02f, .dl_m = 0.004f, .dr_m = 0.004f, .gyro_ok = true, .gyro_rps = 0.01f * t,
            .accel_ok = true, .ax_g = 0.01f * (float)(i % 7), .ay_g = 0.002f, .az_g = 1.0f,
            .sonar_new = (i % 2) == 0, .sonar_m = 1.0f + 0.001f * (float)(i % 50),
        };
        sink += (int)stuck_step(&det, &in);
    }
    clock_gettime(CLOCK_MONOTONIC, &b);
    (void)sink;
    return ((double)(b.tv_sec - a.tv_sec) * 1e9 + (double)(b.tv_nsec - a.tv_nsec)) / n;
}
