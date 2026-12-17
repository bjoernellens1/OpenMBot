/* SPDX-License-Identifier: MIT */
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "imu_gyro_check.h"

/* Runtime validation of burst reads from the IMU FIFO (pure integer C, header only; compiled on the host by
 * tests/test_imu_burst_check.py). This MPU-6886-family clone (WHO_AM_I 0x2E) read garbled data in long bursts
 * when measured, so the driver reads the FIFO byte-wise (one I2C transaction per byte, about 14 per 14-byte
 * packet) unless a boot self-check proves that bursts return the same data.
 *
 * Self-check: the FIFO is filled, then for each "rung" (a burst of 1, 2, 4 packets) several pairs are read:
 * N packets byte-wise, then N packets as ONE burst of N * 14 bytes. Every packet of a pair must be sane
 * (accel norm about 1 g, plausible temperature, gyro below saturation) and the 2N packets, read back to back
 * 5 ms apart, must form a continuous stream (accel, gyro and temperature steps below a few noise LSB; a
 * garbled or shifted burst breaks the continuity), and the FIFO count after the pair must still be a whole
 * number of packets. All pairs of a rung must pass; the largest passing rung is the burst size to use. A rung
 * that fails ends the check (the previous rung stays valid; none passing = byte-wise). */
enum {
    IMU_BURST_PACKET_BYTES = 14,
    IMU_BURST_MAX_PACKETS = 4,
    IMU_BURST_PAIRS_PER_RUNG = 4,
    IMU_BURST_ACCEL_STEP = 1500,     // max |delta| between consecutive samples, raw accel counts (~0.09 g at 2 g)
    IMU_BURST_GYRO_STEP = 1500,      // raw gyro counts (23 dps at 500 dps full scale: a 5 ms step never is)
    IMU_BURST_TEMP_STEP = 100,       // raw temperature counts (~0.3 C)
    IMU_BURST_TEMP_MIN = -13000,     // raw: below -40 C on either MPU formula
    IMU_BURST_TEMP_MAX = 20000,      // raw: above 85 C on either MPU formula
    IMU_BURST_RUNTIME_TEMP_STEP = 250,  // in use: a larger step between packets counts as a suspect burst
    IMU_BURST_RUNTIME_SUSPECTS = 3,     // suspects in a row that turn burst reads off again
};

typedef enum {
    IMU_BURST_MODE_AUTO = 0,   // validate at boot, burst only when it validates
    IMU_BURST_MODE_BYTE = 1,   // probe override: always byte-wise
    IMU_BURST_MODE_BURST = 2,  // probe override: burst without validation (bring-up only)
} imu_burst_mode_t;

typedef enum {
    IMU_BURST_PENDING = 0,
    IMU_BURST_PASS = 1,        // burst validated up to max_packets
    IMU_BURST_FAIL = 2,        // not even one packet validated: byte-wise
} imu_burst_verdict_t;

typedef enum {
    IMU_BURST_OK = 0,
    IMU_BURST_BAD_PACKET,      // a packet failed the sanity check
    IMU_BURST_NOT_CONTINUOUS,  // the byte-wise and burst packets do not form one stream
    IMU_BURST_MISALIGNED,      // FIFO count after the pair is not a whole number of packets
    IMU_BURST_READ_ERROR,      // an I2C error during the check (the caller reports it)
    IMU_BURST_NO_FIFO,         // FIFO mode not active: nothing to validate
} imu_burst_reason_t;

typedef struct {
    imu_burst_verdict_t verdict;
    imu_burst_reason_t reason;
    uint8_t rung_packets;      // packets per half-pair now being tried (1, 2, 4)
    uint8_t pairs_ok;          // passed pairs of the current rung
    uint8_t max_packets_ok;    // largest rung that passed completely (0 = none)
    uint16_t pairs_total;
    int16_t max_accel_step, max_gyro_step, max_temp_step;  // largest continuity steps seen (diagnostic)
} imu_burst_check_t;

static inline void imu_burst_check_init(imu_burst_check_t *c) {
    *c = (imu_burst_check_t){0};
    c->rung_packets = 1;
}

static inline int16_t imu_burst_be16(const uint8_t *p) {
    return (int16_t)((uint16_t)p[0] << 8 | p[1]);
}

static inline int imu_burst_abs(int v) {
    return v < 0 ? -v : v;
}

// Decodes one 14-byte FIFO packet (accel xyz, temp, gyro xyz; gyro first when accel_first is false).
static inline void imu_burst_decode(const uint8_t *p, bool accel_first, int16_t a[3], int16_t *temp, int16_t g[3]) {
    const uint8_t *pa = accel_first ? p : p + 8;
    const uint8_t *pg = accel_first ? p + 8 : p;
    for (int i = 0; i < 3; ++i) {
        a[i] = imu_burst_be16(pa + 2 * i);
        g[i] = imu_burst_be16(pg + 2 * i);
    }
    *temp = imu_burst_be16(p + 6);
}

// One packet: accel norm 0.6 g .. 1.4 g, temperature in the plausible range, gyro below saturation.
static inline bool imu_burst_packet_sane(const uint8_t *p, bool accel_first, float accel_lsb_per_g) {
    int16_t a[3], g[3], temp;
    imu_burst_decode(p, accel_first, a, &temp, g);
    const float x = a[0] / accel_lsb_per_g, y = a[1] / accel_lsb_per_g, z = a[2] / accel_lsb_per_g;
    const float m2 = x * x + y * y + z * z;
    return m2 > 0.6f * 0.6f && m2 < 1.4f * 1.4f && temp >= IMU_BURST_TEMP_MIN && temp <= IMU_BURST_TEMP_MAX
        && !imu_gyro_saturated(g);
}

// Continuity of packet b after packet a; updates the largest steps seen.
static inline bool imu_burst_continuous(imu_burst_check_t *c, const uint8_t *a_pkt, const uint8_t *b_pkt,
                                        bool accel_first) {
    int16_t aa[3], ag[3], at, ba[3], bg[3], bt;
    imu_burst_decode(a_pkt, accel_first, aa, &at, ag);
    imu_burst_decode(b_pkt, accel_first, ba, &bt, bg);
    bool ok = true;
    for (int i = 0; i < 3; ++i) {
        const int da = imu_burst_abs(ba[i] - aa[i]), dg = imu_burst_abs(bg[i] - ag[i]);
        if (da > c->max_accel_step) c->max_accel_step = (int16_t)(da > 32767 ? 32767 : da);
        if (dg > c->max_gyro_step) c->max_gyro_step = (int16_t)(dg > 32767 ? 32767 : dg);
        ok = ok && da <= IMU_BURST_ACCEL_STEP && dg <= IMU_BURST_GYRO_STEP;
    }
    const int dt = imu_burst_abs(bt - at);
    if (dt > c->max_temp_step) c->max_temp_step = (int16_t)(dt > 32767 ? 32767 : dt);
    return ok && dt <= IMU_BURST_TEMP_STEP;
}

static inline void imu_burst_finish_failed(imu_burst_check_t *c, imu_burst_reason_t reason) {
    c->reason = reason;
    c->verdict = c->max_packets_ok ? IMU_BURST_PASS : IMU_BURST_FAIL;
}

// Feeds one pair: `bytewise` then `burst` hold rung_packets packets each (the byte-wise ones were read
// first); count_after is the FIFO count read after both. Returns the verdict (PENDING until the ladder ends).
static inline imu_burst_verdict_t imu_burst_check_pair(imu_burst_check_t *c, const uint8_t *bytewise,
                                                       const uint8_t *burst, uint16_t count_after,
                                                       bool accel_first, float accel_lsb_per_g) {
    if (c->verdict != IMU_BURST_PENDING) {
        return c->verdict;
    }
    const unsigned n = c->rung_packets;
    ++c->pairs_total;
    bool ok = count_after % IMU_BURST_PACKET_BYTES == 0;
    if (!ok) {
        imu_burst_finish_failed(c, IMU_BURST_MISALIGNED);
        return c->verdict;
    }
    for (unsigned i = 0; i < n && ok; ++i) {
        ok = imu_burst_packet_sane(bytewise + i * IMU_BURST_PACKET_BYTES, accel_first, accel_lsb_per_g)
            && imu_burst_packet_sane(burst + i * IMU_BURST_PACKET_BYTES, accel_first, accel_lsb_per_g);
    }
    if (!ok) {
        imu_burst_finish_failed(c, IMU_BURST_BAD_PACKET);
        return c->verdict;
    }
    for (unsigned i = 0; i + 1 < n; ++i) {  // continuity inside each half
        ok = ok && imu_burst_continuous(c, bytewise + i * IMU_BURST_PACKET_BYTES,
                                        bytewise + (i + 1) * IMU_BURST_PACKET_BYTES, accel_first)
            && imu_burst_continuous(c, burst + i * IMU_BURST_PACKET_BYTES,
                                    burst + (i + 1) * IMU_BURST_PACKET_BYTES, accel_first);
    }
    ok = ok && imu_burst_continuous(c, bytewise + (n - 1) * IMU_BURST_PACKET_BYTES, burst, accel_first);
    if (!ok) {
        imu_burst_finish_failed(c, IMU_BURST_NOT_CONTINUOUS);
        return c->verdict;
    }
    if (++c->pairs_ok >= IMU_BURST_PAIRS_PER_RUNG) {
        c->max_packets_ok = (uint8_t)n;
        c->pairs_ok = 0;
        if (n >= IMU_BURST_MAX_PACKETS) {
            c->verdict = IMU_BURST_PASS;
        } else {
            c->rung_packets = (uint8_t)(n * 2);
        }
    }
    return c->verdict;
}

// Result of the self-check combined with the probe override: packets per burst transaction (0 = byte-wise).
static inline uint8_t imu_burst_packets_to_use(imu_burst_mode_t mode, const imu_burst_check_t *c) {
    if (mode == IMU_BURST_MODE_BYTE) {
        return 0;
    }
    if (mode == IMU_BURST_MODE_BURST) {
        return IMU_BURST_MAX_PACKETS;  // forced, unvalidated: the probe is looking at it
    }
    return c->verdict == IMU_BURST_PENDING ? 0 : c->max_packets_ok;
}

// In use: temperature is a slow quantity, so a jump between consecutive packets of a burst read is a sign of a
// shifted or garbled burst. Returns true when burst reads must be turned off again (3 suspects in a row).
typedef struct {
    int16_t last_temp;
    bool have_last;
    uint8_t suspects;
    uint32_t suspects_total;
} imu_burst_guard_t;

static inline bool imu_burst_guard_packet(imu_burst_guard_t *g, const uint8_t *packet) {
    const int16_t temp = imu_burst_be16(packet + 6);
    const bool bad = temp < IMU_BURST_TEMP_MIN || temp > IMU_BURST_TEMP_MAX
        || (g->have_last && imu_burst_abs(temp - g->last_temp) > IMU_BURST_RUNTIME_TEMP_STEP);
    g->last_temp = temp;
    g->have_last = true;
    if (!bad) {
        g->suspects = 0;
        return false;
    }
    ++g->suspects_total;
    return ++g->suspects >= IMU_BURST_RUNTIME_SUSPECTS;
}
