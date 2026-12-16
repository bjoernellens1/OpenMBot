// Host harness for firmware/core/contact_logic.c (tests/test_contact.py, openmbot/contact_replay.py): replays a flat sample
// stream through the real attitude filter (gravity "up" per 5-sample window, like estimation.c) and the contact detector,
// and micro-benchmarks one contact_step.
#include <math.h>
#include <string.h>
#include <time.h>

#include "attitude_logic.h"
#include "contact_logic.h"

#define G 9.80665f
#define WINDOW 5

// Arrays are per IMU sample (n): t_s, acc (n*3, m/s^2 including gravity, FLU), gyro (n*3, rad/s), command, wheel and sonar
// values held at their last received sample. Returns the number of events written (at most max_events).
int contact_replay(long n, const double *t_s, const float *acc, const float *gyro, const float *cmd_v, const float *cmd_w,
    const float *wheel_v, const float *wheel_w, const float *sonar_m, const float *sonar_age_s, contact_event_t *events,
    int max_events, contact_stats_t *stats, float confirm_s) {
    attitude_t att;
    attitude_reset(&att);
    contact_t c;
    contact_reset(&c);
    c.confirm_s = confirm_s;
    float sum_a[3] = {0}, sum_g[3] = {0};
    int in_window = 0;
    int count = 0;
    for (long i = 0; i < n; ++i) {
        for (int k = 0; k < 3; ++k) {
            sum_a[k] += acc[3 * i + k] / G;
            sum_g[k] += gyro[3 * i + k];
        }
        if (++in_window == WINDOW) {
            const float inv = 1.0f / WINDOW;
            const attitude_in_t in = {.dt_s = WINDOW * (n > 1 ? (float)((t_s[n - 1] - t_s[0]) / (double)(n - 1)) : 0.005f),
                .ax_g = sum_a[0] * inv, .ay_g = sum_a[1] * inv, .az_g = sum_a[2] * inv,
                .gx_rps = sum_g[0] * inv, .gy_rps = sum_g[1] * inv, .gz_rps = sum_g[2] * inv,
                .v_mps = wheel_v[i], .v_valid = true, .still = fabsf(wheel_v[i]) < 0.005f && fabsf(wheel_w[i]) < 0.02f};
            attitude_step(&att, &in);
            memset(sum_a, 0, sizeof sum_a);
            memset(sum_g, 0, sizeof sum_g);
            in_window = 0;
        }
        contact_in_t in = {.t_us = (int64_t)llround(t_s[i] * 1e6) + 1, .up_valid = att.valid,
            .up_x = att.gx, .up_y = att.gy, .up_z = att.gz,
            .gz_rps = gyro[3 * i + 2], .cmd_v_mps = cmd_v[i], .cmd_w_rps = cmd_w[i], .wheel_v_mps = wheel_v[i],
            .wheel_w_rps = wheel_w[i], .wheel_fresh = true, .sonar_m = sonar_m[i], .sonar_age_s = sonar_age_s[i]};
        in.ax = acc[3 * i + 0] - G * att.gx;
        in.ay = acc[3 * i + 1] - G * att.gy;
        in.az = acc[3 * i + 2] - G * att.gz;
        contact_event_t e;
        if (att.valid && contact_step(&c, &in, &e) && count < max_events) {
            events[count++] = e;
        }
    }
    if (stats) {
        *stats = c.stats;
    }
    return count;
}

// Mean ns per contact_step over a driving stream with a decelerating pulse of 6 samples every `period` samples (400 = every 2 s;
// 20 = a pulse every 100 ms, the busiest case: the pulse start, onset scan and confirm path run constantly).
double contact_bench_ns(long n, long period) {
    contact_t c;
    contact_reset(&c);
    contact_in_t in = {.up_valid = true, .up_z = 1.0f, .cmd_v_mps = 0.3f, .wheel_v_mps = 0.3f, .wheel_fresh = true,
        .sonar_m = 1.0f, .sonar_age_s = 0.05f};
    contact_event_t e;
    volatile int sink = 0;
    struct timespec t0, t1;
    clock_gettime(CLOCK_MONOTONIC, &t0);
    for (long i = 0; i < n; ++i) {
        in.t_us = 1000 + i * 5000;
        const float s = (float)(i % 17) * 0.02f - 0.15f;
        in.ax = s * 0.5f + ((i % period) >= period / 2 && (i % period) < period / 2 + 6 ? -3.0f : 0.0f);
        in.ay = 0.04f - s * 0.1f;
        in.az = 0.05f * s;
        in.gz_rps = 0.01f * s;
        sink += contact_step(&c, &in, &e);
    }
    clock_gettime(CLOCK_MONOTONIC, &t1);
    (void)sink;
    return ((t1.tv_sec - t0.tv_sec) * 1e9 + (t1.tv_nsec - t0.tv_nsec)) / (double)n;
}

int contact_event_size(void) { return (int)sizeof(contact_event_t); }
int contact_stats_size(void) { return (int)sizeof(contact_stats_t); }
int contact_state_size(void) { return (int)sizeof(contact_t); }
