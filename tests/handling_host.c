/* SPDX-License-Identifier: MIT */
// Host harness for firmware/core/handling_logic.c: whole traces in, per-window states and events out, loaded
// through ctypes by tests/test_handling.py. Row layout (13 floats): dt ax ay az gx gy gz ux uy uz wheel_v
// wheel_w, flags (bit0 up_ok, 1 wheel_ok, 2 driving, 3 armed, 4 wheels_free, 5 gestures, 6 accel_ok, 7 gyro_ok).
#include <stdio.h>
#include <stdint.h>
#include <time.h>

#include "handling_logic.h"

static handling_t h;

void t_reset(void) {
    handling_reset(&h);
}

static void step_row(const float *r, uint32_t flags, uint32_t *events, uint8_t *state) {
    const handling_in_t in = {
        .dt_s = r[0], .accel_ok = (flags >> 6) & 1, .ax_g = r[1], .ay_g = r[2], .az_g = r[3],
        .gyro_ok = (flags >> 7) & 1, .gx_rps = r[4], .gy_rps = r[5], .gz_rps = r[6],
        .up_ok = flags & 1, .ux = r[7], .uy = r[8], .uz = r[9],
        .wheel_ok = (flags >> 1) & 1, .wheel_v_mps = r[10], .wheel_w_rps = r[11],
        .driving = (flags >> 2) & 1, .armed = (flags >> 3) & 1, .wheels_free = (flags >> 4) & 1,
        .gestures = (flags >> 5) & 1,
    };
    *events = handling_step(&h, &in);
    *state = (uint8_t)h.state;
}

// rows: n x 13 floats (last = flags as float); outputs one event word and one state per row.
void t_run(int n, const float *rows, uint32_t *events, uint8_t *states) {
    for (int i = 0; i < n; ++i) {
        step_row(rows + 13 * i, (uint32_t)rows[13 * i + 12], events + i, states + i);
    }
}

// out: state, state_s, handled_s, score, unreliable, on_stand, sigma_xy, sigma_yaw, ref_change, tilt, vib, rate,
// vert, picks, put_downs, tilt_wakes, shakes, taps, hold, handled
void t_out(float *out) {
    const float v[] = {(float)h.state, h.state_s, h.handled_s, h.score, h.pose_unreliable, h.on_stand,
        h.sigma_xy_m, h.sigma_yaw_rad, h.ref_change_rad, h.tilt_rad, h.vib_g, h.rate_rps, h.vert_g,
        (float)h.picks, (float)h.put_downs, (float)h.tilt_wakes, (float)h.shakes, (float)h.taps,
        handling_hold(&h), handling_handled(&h)};
    for (unsigned i = 0; i < sizeof(v) / sizeof(v[0]); ++i) {
        out[i] = v[i];
    }
}

void t_relocalized(void) {
    handling_relocalized(&h);
}

// Mean ns per window over a bumpy synthetic input with all gestures enabled.
double handling_bench_ns(long n) {
    handling_t b;
    handling_reset(&b);
    handling_in_t in = {.dt_s = 0.02f, .accel_ok = true, .gyro_ok = true, .az_g = 1.0f, .up_ok = true,
        .uz = 1.0f, .gestures = true, .wheel_ok = true};
    struct timespec t0, t1;
    clock_gettime(CLOCK_MONOTONIC, &t0);
    uint32_t sink = 0;
    for (long i = 0; i < n; ++i) {
        const float s = (float)(i % 17) * 0.01f;
        in.ax_g = 0.05f * s;
        in.ay_g = 0.04f - s * 0.1f;
        in.az_g = 1.0f + (i % 5 == 0 ? 0.4f : 0.0f);
        in.gx_rps = 0.01f * s;
        in.gz_rps = 0.2f;
        in.wheel_v_mps = 0.3f + 0.01f * s;
        sink += handling_step(&b, &in);
    }
    clock_gettime(CLOCK_MONOTONIC, &t1);
    volatile uint32_t keep = sink + b.picks;
    (void)keep;
    return ((t1.tv_sec - t0.tv_sec) * 1e9 + (t1.tv_nsec - t0.tv_nsec)) / (double)n;
}
