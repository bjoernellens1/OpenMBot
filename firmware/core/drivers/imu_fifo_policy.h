/* SPDX-License-Identifier: MIT */
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* FIFO enable / retry / burst-sizing decisions of the IMU driver (pure integer C, header only; compiled on the
 * host by tests/test_imu_fifo_policy.py).
 *
 * The driver must run the chip in FIFO mode (200 Hz, 14-byte packets) whenever it is not in low power. The
 * bring-up in configure() can fail at one of several stages (the stage is kept for health()['imu']['fifo_stage']);
 * a failure used to leave the driver in the 100 Hz register-polling mode until the next reboot. Now configure()
 * tries again after a DEVICE_RESET, and a driver stuck in polling mode retries at a growing interval. */
enum {
    IMU_FIFO_ATTEMPTS = 2,                  // bring-up attempts per configure(): plain, then after DEVICE_RESET
    IMU_FIFO_RETRY_FIRST_US = 10000000,     // first retry while in polling mode
    IMU_FIFO_RETRY_SECOND_US = 30000000,
    IMU_FIFO_RETRY_LATER_US = 120000000,    // every later retry
    IMU_FIFO_PEER_RECHECK_US = 1000000,    // check an active pose consumer at most once a second
};

typedef enum {
    IMU_FIFO_OK = 0,
    IMU_FIFO_EN_WRITE_FAILED,   // FIFO_EN / USER_CTRL write failed
    IMU_FIFO_COUNT_ERROR,       // FIFO_COUNT read failed
    IMU_FIFO_COUNT_LOW,         // no packet after the settle time: the chip does not fill the FIFO
    IMU_FIFO_COUNT_OVER,        // FIFO already full right after the reset
    IMU_FIFO_HEAD_READ_FAILED,  // reading the first packet failed
    IMU_FIFO_NOT_ONE_G,         // packet does not decode as about 1 g in either order
} imu_fifo_stage_t;

// FIFO is wanted unless the chip is in low power (gyro off, FIFO off, wake-on-motion polling).
static inline bool imu_fifo_wanted(bool low_power) {
    return !low_power;
}

// Does the bring-up attempt (0-based) start with a DEVICE_RESET? The first one only when a reset was requested
// (gyro recovery, hardware reset sequence); every retry does, so a chip left in an odd state is cleared.
static inline bool imu_fifo_attempt_resets(unsigned attempt, bool reset_requested) {
    return attempt > 0 || reset_requested;
}

// After attempt `done` (1-based) ended without FIFO mode: try again?
static inline bool imu_fifo_another_attempt(unsigned done, bool fifo_active, bool low_power) {
    return imu_fifo_wanted(low_power) && !fifo_active && done < IMU_FIFO_ATTEMPTS;
}

// Delay before the next background retry while polling; `retries` is how many background retries ran already.
static inline int64_t imu_fifo_retry_interval_us(unsigned retries) {
    return retries == 0 ? IMU_FIFO_RETRY_FIRST_US : retries == 1 ? IMU_FIFO_RETRY_SECOND_US : IMU_FIFO_RETRY_LATER_US;
}

// A task in polling mode retries the FIFO bring-up once the interval has passed (never in low power or under a probe hold).
static inline bool imu_fifo_background_retry_due(bool fifo_active, bool low_power, bool held, int64_t now_us,
                                                 int64_t last_attempt_us, unsigned retries,
                                                 int64_t retry_not_before_us) {
    return !fifo_active && imu_fifo_wanted(low_power) && !held && now_us >= retry_not_before_us
        && now_us - last_attempt_us >= imu_fifo_retry_interval_us(retries);
}

// Packets of the next read transaction: `burst_packets` (validated, 0 = byte-wise) at most, never more than remain.
static inline size_t imu_fifo_chunk(size_t remaining, uint8_t burst_packets) {
    if (burst_packets == 0) {
        return remaining;  // byte-wise: the whole batch in one call (the transactions are single bytes anyway)
    }
    return remaining < burst_packets ? remaining : burst_packets;
}

// Number of I2C transactions to read `samples` packets with the given burst size, byte-wise = 14 per packet.
static inline unsigned imu_fifo_transactions(size_t samples, uint8_t burst_packets, unsigned packet_bytes) {
    if (burst_packets == 0) {
        return (unsigned)(samples * packet_bytes);
    }
    return (unsigned)((samples + burst_packets - 1) / burst_packets);
}

// Burst size in use after the continuity guard: any trip turns bursts off (byte-wise), the self-check result otherwise.
static inline uint8_t imu_fifo_burst_in_use(uint8_t validated_packets, bool guard_tripped) {
    return guard_tripped ? 0 : validated_packets;
}
