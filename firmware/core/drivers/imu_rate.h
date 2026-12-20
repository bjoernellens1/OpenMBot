/* SPDX-License-Identifier: MIT */
/* Pure C99 header-only IMU ODR / DLPF / poll-cadence / burst-aware auto-scaling
 * and high-rate sample ring helpers for the CyberPi MPU-6050/MPU-6886-compatible IMU.
 *
 * Zero ESP-IDF dependencies: host-compiled and verified by tests/test_imu_rate.py.
 *
 * MPU-6050 / MPU-6886 with DLPF enabled (CONFIG[2:0] in 1..6) runs the internal
 * gyroscope base clock at 1000 Hz:
 *     ODR = 1000 / (1 + SMPLRT_DIV)
 *
 * Supported hardware ODRs: 200, 250, 333, 500, 1000 Hz.
 * Default target is 500 Hz (OPENMBOT_IMU_ODR_HZ = 500):
 *  - When boot burst self-check validates bursts (burst_packets >= 2), the driver
 *    unlocks 500 Hz (or 1000 Hz if requested and burst_packets >= 4) with low-delay
 *    DLPF (2.0 ms) and 8..10 ms FIFO drains.
 *  - When bursts fail validation (byte-wise fallback, burst_packets == 0) or a
 *    runtime burst guard trips, the effective ODR automatically caps at 200 Hz so
 *    the shared 400 kHz I2C bus never saturates or overflows the 1024-byte FIFO.
 */
#ifndef OPENMBOT_IMU_RATE_H
#define OPENMBOT_IMU_RATE_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#ifndef OPENMBOT_IMU_ODR_HZ
#define OPENMBOT_IMU_ODR_HZ 500
#endif

enum {
    IMU_SAMPLE_RING_CAP = 64,   /* power of two: 128 ms @ 500 Hz, 64 ms @ 1000 Hz */
    IMU_SAMPLE_RING_MASK = IMU_SAMPLE_RING_CAP - 1,
    IMU_WOM_POLL_US = 50000,    /* 20 Hz WOM poll in active mode (4x faster than 200 ms debounce) */
};

typedef struct {
    int64_t stamp_us;           /* motion-time stamp (DLPF group delay subtracted), esp_timer us */
    int16_t ax, ay, az;         /* raw chip-axis accelerometer counts */
    int16_t gx, gy, gz;         /* raw chip-axis gyroscope counts */
} openmbot_imu_sample_t;

typedef struct {
    openmbot_imu_sample_t buf[IMU_SAMPLE_RING_CAP];
    uint32_t seq;               /* monotonically increasing count of pushed samples */
} imu_sample_ring_t;

static inline bool imu_rate_valid(int hz) {
    return hz == 200 || hz == 250 || hz == 333 || hz == 500 || hz == 1000;
}

/* Snap any positive requested rate to the nearest supported 1 kHz / (1 + div) ODR. */
static inline uint16_t imu_rate_snap_hz(int req_hz) {
    if (req_hz <= 225) {
        return 200u;
    }
    if (req_hz <= 290) {
        return 250u;
    }
    if (req_hz <= 415) {
        return 333u;
    }
    if (req_hz <= 750) {
        return 500u;
    }
    return 1000u;
}

/* Burst-aware safe ODR cap:
 *  - byte-wise (0): 200 Hz max (~52% bus share at 400 kHz; higher would saturate I2C)
 *  - 1-pkt burst:   333 Hz max (~15% bus share)
 *  - 2-pkt burst:   500 Hz max (~19% bus share)
 *  - 4-pkt burst:  1000 Hz max (~34% bus share at 1 kHz, ~17% at 500 Hz)
 */
static inline uint16_t imu_rate_effective_hz(int req_hz, uint8_t burst_packets) {
    uint16_t hz = imu_rate_snap_hz(req_hz);
    uint16_t cap = 200u;
    if (burst_packets >= 4u) {
        cap = 1000u;
    } else if (burst_packets >= 2u) {
        cap = 500u;
    } else if (burst_packets >= 1u) {
        cap = 333u;
    }
    return hz > cap ? cap : hz;
}

/* MPU-6050/6886 SMPLRT_DIV register (0x19) for 1 kHz DLPF base clock. */
static inline uint8_t imu_rate_to_smplrt_div(uint16_t hz) {
    switch (hz) {
        case 1000u: return 0u;
        case 500u:  return 1u;
        case 333u:  return 2u;
        case 250u:  return 3u;
        default:    return 4u;  /* 200 Hz */
    }
}

/* MPU-6050/6886 CONFIG[2:0] DLPF matched to ODR to minimise group delay without aliasing:
 *  - 200 Hz:      DLPF 3 (42 Hz gyro / 44 Hz accel, 4.8 ms delay)
 *  - 250..333 Hz: DLPF 2 (98 Hz gyro / 94 Hz accel, 3.0 ms delay)
 *  - 500..1000 Hz: DLPF 1 (188 Hz gyro / 184 Hz accel, 2.0 ms delay)
 */
static inline uint8_t imu_rate_to_dlpf(uint16_t hz) {
    if (hz >= 500u) {
        return 1u;
    }
    if (hz >= 250u) {
        return 2u;
    }
    return 3u;
}

/* Nominal sample period in nanoseconds (exact 1e9 / (1000 / (1 + div))). */
static inline int32_t imu_rate_to_period_ns(uint16_t hz) {
    return (int32_t)(imu_rate_to_smplrt_div(hz) + 1u) * 1000000;
}

/* Exact nominal hardware ODR in Hz (333.333... for div=2). */
static inline float imu_rate_nominal_hz(uint16_t hz) {
    return 1000.0f / (float)(imu_rate_to_smplrt_div(hz) + 1u);
}

/* FIFO drain poll interval (ms) balancing low latency against FreeRTOS wakeup/I2C overhead. */
static inline uint32_t imu_rate_poll_ms(uint16_t active_hz, uint8_t burst_packets) {
    if (burst_packets == 0u) {
        return 20u;  /* byte-wise 200 Hz: 4 pkts/drain, low wakeup count */
    }
    if (active_hz >= 1000u) {
        return 8u;   /* 8 pkts/drain (2x4-pkt burst): ~10 ms total latency, large FIFO margin */
    }
    return 10u;      /* 200..500 Hz burst: 2..5 pkts/drain, 10 ms max FIFO age */
}

/* Safe FIFO bring-up fill wait (ms) targeting ~16 samples (~224 bytes << 1024-byte FIFO). */
static inline uint32_t imu_rate_bringup_wait_ms(uint16_t hz) {
    const uint32_t period_ms = (uint32_t)imu_rate_to_smplrt_div(hz) + 1u;
    uint32_t ms = 16u * period_ms;
    if (ms < 20u) {
        ms = 20u;
    } else if (ms > 100u) {
        ms = 100u;
    }
    return ms;
}

/* Safe wait (ms) for at least one packet after reset during FIFO bring-up. */
static inline uint32_t imu_rate_head_wait_ms(uint16_t hz) {
    const uint32_t period_ms = (uint32_t)imu_rate_to_smplrt_div(hz) + 1u;
    uint32_t ms = 4u * period_ms + 5u;
    if (ms < 10u) {
        ms = 10u;
    } else if (ms > 30u) {
        ms = 30u;
    }
    return ms;
}

/* Safe wait (ms) for 2*rung_packets + 2 packets during boot burst validation. */
static inline uint32_t imu_rate_burst_wait_ms(size_t rung_packets, uint16_t hz) {
    const uint32_t period_ms = (uint32_t)imu_rate_to_smplrt_div(hz) + 1u;
    uint32_t ms = (uint32_t)(2u * rung_packets + 2u) * period_ms + 5u;
    if (ms < 10u) {
        ms = 10u;
    } else if (ms > 60u) {
        ms = 60u;
    }
    return ms;
}

static inline void imu_sample_ring_init(imu_sample_ring_t *r) {
    r->seq = 0u;
}

static inline void imu_sample_ring_push(imu_sample_ring_t *r, const openmbot_imu_sample_t *s) {
    r->buf[r->seq & IMU_SAMPLE_RING_MASK] = *s;
    ++r->seq;
}

static inline uint32_t imu_sample_ring_push_batch(imu_sample_ring_t *r, const openmbot_imu_sample_t *batch, size_t n) {
    for (size_t i = 0u; i < n; ++i) {
        r->buf[r->seq & IMU_SAMPLE_RING_MASK] = batch[i];
        ++r->seq;
    }
    return r->seq;
}

/* Drain oldest-first unread samples starting at *cursor into out[0..max_samples).
 * If the consumer fell more than IMU_SAMPLE_RING_CAP behind, skips to the oldest
 * retained sample. Advances *cursor to the next unread sequence. */
static inline size_t imu_sample_ring_drain(const imu_sample_ring_t *r, uint32_t *cursor,
                                           openmbot_imu_sample_t *out, size_t max_samples) {
    if (r == NULL || cursor == NULL || out == NULL || max_samples == 0u) {
        return 0u;
    }
    uint32_t cur = *cursor;
    const uint32_t head = r->seq;
    uint32_t avail = head - cur;
    if (avail == 0u) {
        return 0u;
    }
    if (avail > IMU_SAMPLE_RING_CAP) {
        cur = head - IMU_SAMPLE_RING_CAP;
        avail = IMU_SAMPLE_RING_CAP;
    }
    const size_t take = avail < max_samples ? (size_t)avail : max_samples;
    for (size_t i = 0u; i < take; ++i) {
        out[i] = r->buf[(cur + (uint32_t)i) & IMU_SAMPLE_RING_MASK];
    }
    *cursor = cur + (uint32_t)take;
    return take;
}

#ifdef __cplusplus
}
#endif

#endif /* OPENMBOT_IMU_RATE_H */
