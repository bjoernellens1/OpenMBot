/* SPDX-License-Identifier: MIT */
// Host harness for firmware/core/stamp.h and firmware/core/drivers/imu_clock.h
// (compiled by tests/test_timestamps.py and scripts/timestamps_bench.py as a shared library).
#include <stdint.h>
#include <time.h>

#include "imu_clock.h"
#include "stamp.h"

static imu_clock_t clk;

int64_t ts_first_byte(int64_t read_us, uint32_t frame, uint32_t after, uint32_t buffered, int64_t not_before) {
    return stamp_first_byte_us(read_us, frame, after, buffered, not_before);
}
int64_t ts_midpoint(int64_t req, int64_t first) { return stamp_midpoint_us(req, first); }
uint32_t ts_rtt(int64_t req, int64_t first) { return stamp_rtt_us(req, first); }
int64_t ts_echo(int64_t first, int32_t mm) { return stamp_echo_us(first, mm); }
uint32_t ts_i2c(uint32_t bytes) { return stamp_i2c_us(bytes); }

void ic_init(int32_t nominal_ns) { imu_clock_init(&clk, nominal_ns); }
void ic_gap(void) { imu_clock_gap(&clk); }
int64_t ic_batch(int64_t t_ref_ns, uint32_t n, uint32_t remaining) { return imu_clock_batch(&clk, t_ref_ns, n, remaining); }
int32_t ic_period(void) { return clk.period_ns; }
int32_t ic_jitter(void) { return clk.jitter_ns; }
int64_t ic_sample(uint32_t from_newest) { return imu_clock_sample_ns(&clk, from_newest); }
int ic_dlpf_delay(int cfg) { return imu_dlpf_delay_us[cfg]; }

// Nanoseconds per call, averaged over `iterations`, for the stamping hot paths.
static volatile int64_t sink;
double ts_bench_backdate(long iterations) {
    struct timespec a, b;
    clock_gettime(CLOCK_MONOTONIC, &a);
    int64_t t = 1000000;
    for (long i = 0; i < iterations; ++i) {
        int64_t first = stamp_first_byte_us(t, 10 + (uint32_t)(i & 3), (uint32_t)(i & 7), (uint32_t)(i & 15), 0);
        t += 20000;
        sink = stamp_midpoint_us(first - 500, first) + stamp_echo_us(first, 1234);
    }
    clock_gettime(CLOCK_MONOTONIC, &b);
    return ((b.tv_sec - a.tv_sec) * 1e9 + (b.tv_nsec - a.tv_nsec)) / (double)iterations;
}
double ts_bench_imu(long iterations) {
    struct timespec a, b;
    imu_clock_t c;
    imu_clock_init(&c, 5000000);
    clock_gettime(CLOCK_MONOTONIC, &a);
    int64_t t = 1000000000;
    for (long i = 0; i < iterations; ++i) {
        t += 20000000;
        sink = imu_clock_batch(&c, t, 4, 0);
    }
    clock_gettime(CLOCK_MONOTONIC, &b);
    return ((b.tv_sec - a.tv_sec) * 1e9 + (b.tv_nsec - a.tv_nsec)) / (double)iterations;
}
