/* SPDX-License-Identifier: MIT */
#pragma once

#include <stdint.h>

/* Acquisition-time arithmetic (docs/TIMING.md). Pure integer C, header only, no ESP calls, no
 * allocation: the same file is compiled on the host by tests/test_timestamps.py and the
 * micro-benchmark. All times are esp_timer_get_time() microseconds (one monotonic device base). */

// One UART byte on the mBuild bus: 10 bits (start, 8 data, stop) at 921600 baud = 10850.7 ns.
enum { STAMP_BYTE_NS = 10851 };

// Time of the first byte of a frame. read_us is taken right after uart_read_bytes() returned and
// is taken as the arrival of the newest known byte; the frame's first byte lies
// (frame bytes + bytes after its last byte in the chunk + bytes still buffered in the driver)
// byte times earlier. The result never precedes not_before_us (a reply cannot precede its request).
static inline int64_t stamp_first_byte_us(int64_t read_us, uint32_t frame_bytes, uint32_t after_in_chunk,
                                          uint32_t buffered, int64_t not_before_us) {
    int64_t back_us = (int64_t)(((uint64_t)frame_bytes + after_in_chunk + buffered) * STAMP_BYTE_NS / 1000u);
    int64_t t = read_us - back_us;
    return t < not_before_us ? not_before_us : t;
}

// Request/reply sensor: the module samples between request and reply, so the stamp is the midpoint.
static inline int64_t stamp_midpoint_us(int64_t request_us, int64_t first_reply_us) {
    return first_reply_us <= request_us ? first_reply_us : request_us + (first_reply_us - request_us) / 2;
}

// Round trip request -> first reply byte: the bound on a midpoint stamp is +-rtt/2.
static inline uint32_t stamp_rtt_us(int64_t request_us, int64_t first_reply_us) {
    return first_reply_us <= request_us ? 0u : (uint32_t)(first_reply_us - request_us);
}

// Ultrasonic push: the reply leaves the module after the echo came back, so the reflection
// happened half the echo flight time (range / 343 m/s) before it: 2.915 us per millimetre.
// Module processing delay is not subtracted (unknown; calibrate with STAMP_ULTRASONIC_PROCESSING_US).
enum { STAMP_ULTRASONIC_PROCESSING_US = 0 };
static inline int64_t stamp_echo_us(int64_t first_byte_us, int32_t range_mm) {
    if (range_mm < 0) {
        range_mm = 0;
    }
    return first_byte_us - STAMP_ULTRASONIC_PROCESSING_US - (int64_t)range_mm * 2915 / 1000;
}

// I2C transfer time of a register read at 400 kHz: 9 clocks per byte, address+register+restart
// +address overhead of 4 bytes.
static inline uint32_t stamp_i2c_us(uint32_t bytes) {
    return (bytes + 4u) * 9u * 1000000u / 400000u;
}
