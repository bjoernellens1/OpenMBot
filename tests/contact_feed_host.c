// Host harness for firmware/core/contact_feed.c (tests/test_contact_feed.py): drives the real feed + detector with raw chip counts, stress
// tests the seqlock with a second thread and micro-benchmarks the per-sample path as the IMU task runs it.
#include <pthread.h>
#include <stdint.h>
#include <string.h>
#include <time.h>

#include "contact_capture.h"
#include "contact_feed.h"

bool contact_feed_test_ctx_read(contact_ctx_t *out);

static cap_rec_t cap_ring[CAP_RING_DEFAULT], cap_slots[CAP_SLOTS * CAP_WIN];
static uint32_t host_tick(void) {
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return (uint32_t)(t.tv_sec * 1000000000ull + (uint64_t)t.tv_nsec);
}
void h_init(void) { contact_feed_init(); contact_capture_attach(0, 0, 0, 0, 0); }
void h_attach(int capacity) { contact_capture_attach(cap_ring, (uint32_t)capacity, cap_slots, host_tick, 1000000000u); }
int h_attach_fail(int which) {  // 1 ring missing, 2 windows missing, 3 ring too small
    contact_capture_attach(which == 1 ? 0 : cap_ring, which == 3 ? 100 : CAP_RING_DEFAULT, which == 2 ? 0 : cap_slots, 0, 0);
    return contact_capture_attach_status();
}
long h_capture(cap_stats_t *s) { *s = contact_capture_stats(); return (long)sizeof(*s); }
int h_info(uint8_t *out) {
    const uint8_t sha[16] = {1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16};
    cap_timing_t t;
    contact_feed_timing(&t);
    cap_source_t src;
    contact_feed_source(&src);
    return (int)contact_capture_info(out, 123456789, sha, &t, &src, 0);
}
// Info with a fixed, recognisable IMU block (every field a different value) so the host decoder is checked field by field.
int h_info_imu(uint8_t *out) {
    const uint8_t sha[16] = {0};
    cap_timing_t t;
    contact_feed_timing(&t);
    cap_source_t src;
    contact_feed_source(&src);
    cap_imu_info_t m;
    memset(&m, 0, sizeof(m));
    m.mode = 2; m.fifo_stage = 3; m.check_verdict = 2; m.check_reason = 5; m.burst_packets = 0; m.read_mode_req = 0; m.gyro_valid = 1;
    m.retry_state = CAP_RETRY_DEFERRED_PEER; m.who_am_i = 0x2E; m.gyro_cfg = 0x08; m.accel_cfg = 0x00; m.low_power = 0; m.direct_burst_regs = 1; m.head_valid = 1;
    m.fifo_stage_count = 7; m.fifo_count_max = 280;
    m.fifo_attempts = 2; m.fifo_retries = 4; m.fifo_deferrals = 9; m.retry_in_ms = 800; m.last_attempt_age_ms = 61000; m.i2c_errors = 3; m.reinits = 1;
    m.configure_failures = 1; m.last_i2c_error = -263; m.last_i2c_reg = 0x72; m.configured_rate_mhz = 100000; m.driver_rate_mhz = 99500;
    for (int s = 0; s < CAP_IMU_SNAPS; ++s) {
        m.snap[s].attempt = (uint16_t)(s == 2 ? 0 : s + 1);
        m.snap[s].ok_mask = 0xFFFE;
        m.snap[s].t_ms = 1000u * (unsigned)(s + 1);
        for (int r = 0; r < CAP_IMU_REGS; ++r) {
            m.snap[s].reg[r] = (uint8_t)(0x10 * s + r);
        }
    }
    for (int i = 0; i < 14; ++i) {
        m.head[i] = (uint8_t)(0xA0 + i);
    }
    return (int)contact_capture_info(out, 123456789, sha, &t, &src, &m);
}
void h_direct(int64_t t_us, float alsb, float glsb, uint32_t cmd, int a0, int a1, int a2, int g2) {
    const int16_t a[3] = {(int16_t)a0, (int16_t)a1, (int16_t)a2}, g[3] = {0, 0, (int16_t)g2};
    contact_feed_direct_sample(t_us, alsb, glsb, cmd, a, g);
}
void h_source(cap_source_t *s) { contact_feed_source(s); }
int h_source_size(void) { return (int)sizeof(cap_source_t); }
int h_read(int buffer, uint32_t index, int n, uint32_t expect, uint8_t *out, uint8_t *flags, uint32_t *seq) {
    return (int)contact_capture_read((uint8_t)buffer, index, (uint32_t)n, expect, out, flags, seq);
}
void h_mark(void) { contact_capture_request_mark(); }
int h_allowed(int lease, int driving) { return contact_capture_export_allowed(lease, driving); }
void h_ctx(int up_valid, int wheel_valid, float v, float w, int64_t wheel_us, float sonar_m, int64_t sonar_us, float bias) {
    contact_ctx_t c = {.up_valid = up_valid, .wheel_valid = wheel_valid, .up = {0, 0, 1}, .bias_rps = bias, .wheel_v_mps = v,
        .wheel_w_rps = w, .wheel_us = wheel_us, .sonar_m = sonar_m, .sonar_us = sonar_us};
    contact_feed_ctx_publish(&c);
}
void h_begin(int64_t newest_us, int32_t period_ns, uint32_t n, float alsb, float glsb, uint32_t cmd) {
    contact_feed_begin(newest_us, period_ns, n, alsb, glsb, cmd);
}
void h_sample(int a0, int a1, int a2, int g2) {
    const int16_t a[3] = {(int16_t)a0, (int16_t)a1, (int16_t)a2}, g[3] = {0, 0, (int16_t)g2};
    contact_feed_sample(a, g);
}
int h_event(contact_wire_event_t *e) { return contact_feed_event_read(e); }
void h_stats(contact_feed_stats_t *s) { *s = contact_feed_stats(); }
int h_event_size(void) { return (int)sizeof(contact_wire_event_t); }
int h_stats_size(void) { return (int)sizeof(contact_feed_stats_t); }

// ---- seqlock stress: the writer publishes records whose fields all carry the same counter; a torn read shows as a mismatch.
static volatile int stop_flag;
static void *writer(void *arg) {
    (void)arg;
    float k = 1.0f;
    while (!stop_flag) {
        contact_ctx_t c;
        memset(&c, 0, sizeof c);
        c.up_valid = true;
        c.up[0] = c.up[1] = c.up[2] = c.bias_rps = c.wheel_v_mps = c.wheel_w_rps = c.sonar_m = k;
        c.wheel_us = c.sonar_us = (int64_t)k;
        contact_feed_ctx_publish(&c);
        k += 1.0f;
    }
    return NULL;
}
long h_stress(long reads, long *torn) {
    pthread_t t;
    contact_feed_init();  // an empty slot reads as unpublished, so only the writer thread's records are seen
    stop_flag = 0;
    pthread_create(&t, NULL, writer, NULL);
    long ok = 0;
    *torn = 0;
    for (long i = 0; i < reads; ++i) {
        contact_ctx_t c;
        if (!contact_feed_test_ctx_read(&c)) {
            continue;
        }
        ++ok;
        const float k = c.up[0];
        if (c.up[1] != k || c.up[2] != k || c.bias_rps != k || c.wheel_v_mps != k || c.wheel_w_rps != k || c.sonar_m != k
            || c.wheel_us != (int64_t)k || c.sonar_us != (int64_t)k) {
            ++*torn;
        }
    }
    stop_flag = 1;
    pthread_join(t, NULL);
    return ok;
}

// Mean ns per sample of the IMU-task path: one begin per burst of 4 samples (the usual 20 ms poll), the rest per sample. period = pulse period
// in samples (0 = none), like contact_bench_ns.
double h_bench_ns(long n, long period) {
    contact_feed_init();
    if (period < 0) {  // capture attached, trigger every |period| samples
        contact_capture_attach(cap_ring, CAP_RING_DEFAULT, cap_slots, host_tick, 1000000000u);
        period = -period;
    } else {
        contact_capture_attach(0, 0, 0, 0, 0);
    }
    h_ctx(1, 1, 0.3f, 0.0f, 1000, 1.0f, 1000, 0.0f);
    volatile int sink = 0;
    struct timespec t0, t1;
    clock_gettime(CLOCK_MONOTONIC, &t0);
    int64_t t = 1000000;
    for (long i = 0; i < n; i += 4) {
        t += 20000;
        contact_feed_begin(t, 5000000, 4, 16384.0f, 65.5f, 300u);
        for (int k = 0; k < 4; ++k) {
            const long j = i + k;
            const int s = (int)(j % 17) - 8;
            int16_t a[3] = {(int16_t)(s * 20 + (period && (j % period) >= period / 2 && (j % period) < period / 2 + 6 ? -6000 : 0)),
                (int16_t)(s * 5), (int16_t)(16384 + s * 3)};
            int16_t g[3] = {0, 0, (int16_t)s};
            contact_feed_sample(a, g);
        }
    }
    clock_gettime(CLOCK_MONOTONIC, &t1);
    contact_wire_event_t e;
    sink += contact_feed_event_read(&e);
    (void)sink;
    return ((t1.tv_sec - t0.tv_sec) * 1e9 + (t1.tv_nsec - t0.tv_nsec)) / (double)n;
}
