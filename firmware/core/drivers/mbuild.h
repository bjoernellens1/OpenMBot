/* SPDX-License-Identifier: MIT */

#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "esp_err.h"
#include "sdkconfig.h"

#include "mbuild_frames.h"

typedef enum {
    MBUILD_BATTERY,
    MBUILD_LEFT_ENCODER,
    MBUILD_RIGHT_ENCODER,
    MBUILD_SONAR,
    MBUILD_SENSOR_COUNT,
} mbuild_sensor_t;

// One finished request: a decoded reply (SAMPLE / NO_ECHO) or MBUILD_MISSED (timeout, bad payload,
// failed write). receipt_us is the time the reply bytes were read; stamp_us is the acquisition
// time (midpoint between the request and the back-dated first reply byte, docs/TIMING.md) and
// rtt_us the request -> first reply byte round trip that bounds its error (+-rtt/2).
typedef struct {
    mbuild_sensor_t sensor;
    mbuild_result_t result;
    int64_t receipt_us;
    int32_t wire_value;
    float angle_rad;
    int64_t stamp_us;
    uint32_t rtt_us;
} mbuild_completion_t;

enum { MBUILD_RX_CAPACITY = 256, MBUILD_COMPLETIONS_MAX = 8 };

// Bus utilisation and pipeline health (native_core.drivers()['bus']).
typedef struct {
    uint32_t tx_bps, rx_bps;     // bytes per second over the last full second (tx incl. motor/light frames)
    uint32_t outstanding;        // requests in flight now
    uint32_t misses, late, malformed;
    uint32_t tx_bytes, rx_bytes;
    uint32_t sent[MBUILD_SENSOR_COUNT];
    uint32_t max_latency_us[MBUILD_SENSOR_COUNT];
    // Encoder polling over the last full second (health()['encoders']): replies per second x 1000 per wheel
    // (target 50 Hz each, 100 Hz together), request -> reply latency, send delay behind the schedule.
    uint32_t enc_rate_mhz[2];
    uint32_t enc_mean_latency_us, enc_window_max_latency_us, enc_window_max_lag_us;
    uint32_t enc_window_sent, enc_window_misses, enc_max_lag_us;
} mbuild_bus_t;

// One module found by mbuild_enumerate: its 16-bit type (e.g. 0x630F) and block.
enum { MBUILD_ENUM_MAX = 8 };
typedef struct {
    uint16_t type;
    uint8_t block;
} mbuild_module_t;

// Shield power getters (docs/POWER.md "Power state"): block 1 (0x6707) commands 117, 118, 119, 120, 121 and 123 are
// polled in rotation by one engine slot (about 1 Hz for the whole set) and kept raw. Command 113 (battery) is
// the MBUILD_BATTERY sensor. Meaning of 119/120/121/123 is tentative.
enum { MBUILD_POWER_GETTERS = 6, MBUILD_POWER_VALUE_MAX = 5 };
typedef struct {
    uint8_t cmd;                              // 117, 118, 119, 120, 121, 123
    uint8_t length;                           // payload bytes expected
    uint8_t value[MBUILD_POWER_VALUE_MAX];    // last reply payload (after the command byte)
    int64_t receipt_us;                       // 0 = never answered
    uint32_t replies, misses;
} mbuild_power_getter_t;
typedef struct {
    mbuild_power_getter_t getter[MBUILD_POWER_GETTERS];
} mbuild_power_raw_t;
// Non-blocking copy of the last raw replies (any task).
void mbuild_power_raw(mbuild_power_raw_t *out);
void mbuild_set_power_polled(bool polled);

esp_err_t mbuild_init(void);
// Write one complete motor frame; only the acquisition task (UART2 owner) may call this.
bool mbuild_write_motor(const uint8_t *frame, size_t length);
// Write one complete module-light frame (acquisition task only; no reply is read).
bool mbuild_write_frame(const uint8_t *frame, size_t length);
// Bring-up: send a frame and capture raw reply bytes until the deadline.
size_t mbuild_probe(const uint8_t *frame, size_t length, uint8_t *out, size_t capacity, int64_t deadline_us);
// Non-blocking acquisition step (acquisition task only): consume every received byte, match
// replies to outstanding requests, expire timed-out ones, send due requests (at most
// MAX_OUTSTANDING on the bus, extra_outstanding counts requests sent elsewhere). Writes the
// finished requests to out (capacity >= MBUILD_COMPLETIONS_MAX) and returns how many. When
// there was nothing to send or receive it waits up to wait_ticks for the next byte.
// Never flushes the receive ring: pushed frames and other modules' replies are kept.
size_t mbuild_poll(int64_t now_us, unsigned extra_outstanding, int wait_ticks,
                   mbuild_completion_t *out, size_t capacity);
// Stop / resume polling one sensor (a pushing module is not polled).
void mbuild_set_polled(mbuild_sensor_t sensor, bool polled);
mbuild_bus_t mbuild_bus(void);

// Boot discovery (acquisition task / UART2 owner only; no allocation, under 1 s total):
// (a) query block 0; if a module answers, send assign_id(2) and collect every assign_id
// reply for ~150 ms, else (b) probe blocks 2..8 with query_version and identify each
// answer with get_centimeter / get_state. Fills the caller's table (at most capacity
// entries) and records the result for mbuild_block_for_type and the sonar poll.
void mbuild_enumerate(mbuild_module_t *table, size_t capacity);
// Hardware reset (acquisition task only): flush UART2, re-baud, forget the enumeration and the in-flight
// requests; call mbuild_enumerate afterwards. mbuild_module_count is the size of the latest enumeration.
void mbuild_reset_bus(void);
uint8_t mbuild_module_count(void);
// Block the last enumeration assigned to `type`, or 0 when not found.
uint8_t mbuild_block_for_type(uint16_t type);

// Pure parser for one assign_id reply frame (F0 BLOCK 10 TYPE_HI TYPE_LO CS F7,
// measured on the robot); mirrored by tests/test_mbuild_enum.py.
bool mbuild_parse_assign_reply(const uint8_t *frame, size_t length, uint16_t *type, uint8_t *block);

// Recovery experiments for a shield that went silent (acquisition task only): returns the bytes received after the
// variant. Per-baud counts of the sweep are in mbuild_recover_baud_rx() (bauds 115200, 57600, 9600, 230400, 460800,
// 1000000, 921600).
enum {
    MBUILD_RECOVER_PLAIN = 0,
    MBUILD_RECOVER_BAUD_SWEEP = 1,
    MBUILD_RECOVER_BREAK = 2,
    MBUILD_RECOVER_LONG_LOW = 3,
    MBUILD_RECOVER_ASSIGN = 4,
    MBUILD_RECOVER_IDLE = 5,
    MBUILD_RECOVER_COUNT = 6,
    MBUILD_RECOVER_BAUDS = 7,
};
uint32_t mbuild_recover(int variant);
const uint32_t *mbuild_recover_baud_rx(void);
