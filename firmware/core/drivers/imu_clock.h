/* SPDX-License-Identifier: MIT */
#pragma once

#include <stdint.h>

/* Per-sample timestamps for the IMU FIFO (docs/TIMING.md). Pure integer C, header only, no
 * allocation, no float: compiled on the host by tests/test_timestamps.py.
 *
 * The chip produces samples on its own clock (ODR 200 Hz nominal, off by up to a few percent).
 * The task only learns "n new samples exist" at poll times. The newest sample of a batch is
 * constrained to (t_ref - remaining*P - P, t_ref - remaining*P], where t_ref is the instant the
 * FIFO_COUNT register was read (midpoint of that I2C transfer), P the sample period and
 * `remaining` the samples that stay in the FIFO after this batch. The tracker dead-reckons
 * newest = previous newest + n*P and clamps it into that window: after a few polls the
 * phase sits at the minimum observed age (well under 1 ms), and the clamp pressure is also the
 * ODR drift measurement: every 2 s window the effective period (delta time / delta samples)
 * updates P through a low-pass (gain 1/2 for the first 12 windows, then 1/4), limited to +-5 % of nominal. */
/* Group delay of the on-chip DLPF (MPU-6050 register map, CONFIG[2:0], gyro column; the
 * accelerometer is within 0.1 ms of it). The firmware configures DLPF 3 (42 Hz): 4.8 ms. Stamps
 * refer to when the motion happened, so this constant is subtracted. */
static const uint16_t imu_dlpf_delay_us[7] = {0, 2000, 3000, 4800, 8300, 13400, 19000};
enum { IMU_CLOCK_WINDOW_NS = 2000000000, IMU_CLOCK_FAST_WINDOWS = 12, IMU_CLOCK_LIMIT_PCT = 5 };

typedef struct {
    int64_t last_ns;       // time of the newest accounted sample (0 = unanchored)
    int32_t period_ns;     // current sample period estimate
    int32_t nominal_ns;
    uint64_t total;        // samples accounted since anchor
    int64_t win_ns;        // window start (reconstructed time of the newest sample then)
    uint64_t win_total;
    uint32_t clamp_hi, clamp_lo;  // pull-downs / pull-ups, diagnostics
    uint32_t windows;      // completed drift windows (first ones adapt faster)
    int32_t jitter_ns;     // slow mean |phase correction| per batch (stamp jitter estimate)
} imu_clock_t;

static inline void imu_clock_init(imu_clock_t *c, int32_t nominal_ns) {
    c->last_ns = 0;
    c->period_ns = c->nominal_ns = nominal_ns;
    c->total = c->win_total = 0;
    c->win_ns = 0;
    c->clamp_hi = c->clamp_lo = 0;
    c->jitter_ns = 0;
    c->windows = 0;
}

// FIFO reset, overflow or I2C failure: samples were lost, so re-anchor on the next batch.
static inline void imu_clock_gap(imu_clock_t *c) {
    c->last_ns = 0;
    c->win_ns = 0;
}

// Account a batch of n >= 1 samples; returns the time (ns) of its newest sample.
static inline int64_t imu_clock_batch(imu_clock_t *c, int64_t t_ref_ns, uint32_t n, uint32_t remaining) {
    const int64_t p = c->period_ns;
    const int64_t hi = t_ref_ns - (int64_t)remaining * p;
    const int64_t lo = hi - p;
    int64_t t;
    if (c->last_ns == 0) {
        t = hi;
        c->win_ns = t;
        c->win_total = c->total + n;
    } else {
        t = c->last_ns + (int64_t)n * p;
        const int64_t before = t;
        if (t > hi) {
            t = hi;
            ++c->clamp_hi;
        } else if (t <= lo) {
            t = lo + 1;
            ++c->clamp_lo;
        }
        {
            const int64_t d = before > t ? before - t : t - before;
            c->jitter_ns += (int32_t)((d - c->jitter_ns) / 16);
        }
    }
    c->last_ns = t;
    c->total += n;
    if (c->win_ns && t - c->win_ns >= IMU_CLOCK_WINDOW_NS && c->total > c->win_total) {
        const int64_t measured = (t - c->win_ns) / (int64_t)(c->total - c->win_total);
        const int64_t span = (int64_t)c->nominal_ns * IMU_CLOCK_LIMIT_PCT / 100;
        int64_t next = c->period_ns + (measured - c->period_ns) / (c->windows < IMU_CLOCK_FAST_WINDOWS ? 2 : 4);
        ++c->windows;
        if (next < c->nominal_ns - span) {
            next = c->nominal_ns - span;
        } else if (next > c->nominal_ns + span) {
            next = c->nominal_ns + span;
        }
        c->period_ns = (int32_t)next;
        c->win_ns = t;
        c->win_total = c->total;
    }
    return t;
}

// Time (ns) of the sample `from_newest` places before the newest one of the last batch.
static inline int64_t imu_clock_sample_ns(const imu_clock_t *c, uint32_t from_newest) {
    return c->last_ns - (int64_t)from_newest * c->period_ns;
}
