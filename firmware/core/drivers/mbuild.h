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

typedef struct {
    int64_t receipt_us;
    int32_t wire_value;
    float angle_rad;
    unsigned examined;
    size_t max_rx_buffered;
    #if CONFIG_FREERTOS_GENERATE_RUN_TIME_STATS
    bool partial_frame;
    #endif
} mbuild_reply_t;

enum { MBUILD_RX_CAPACITY = 256 };

// One module found by mbuild_enumerate: its 16-bit type (e.g. 0x630F) and block.
enum { MBUILD_ENUM_MAX = 8 };
typedef struct {
    uint16_t type;
    uint8_t block;
} mbuild_module_t;

esp_err_t mbuild_init(void);
// Write one complete motor frame; only the acquisition task (UART2 owner) may call this.
bool mbuild_write_motor(const uint8_t *frame, size_t length);
// Write one complete module-light frame (acquisition task only; no reply is read).
bool mbuild_write_frame(const uint8_t *frame, size_t length);
// Bring-up: send a frame and capture raw reply bytes until the deadline.
size_t mbuild_probe(const uint8_t *frame, size_t length, uint8_t *out, size_t capacity, int64_t deadline_us);
// Parse pushed frames (report mode) already received; no-op when no module pushes.
void mbuild_service_pushes(void);
mbuild_result_t mbuild_read(mbuild_sensor_t sensor, int64_t deadline_us, mbuild_reply_t *reply);

// Boot discovery (acquisition task / UART2 owner only; no allocation, under 1 s total):
// (a) query block 0; if a module answers, send assign_id(2) and collect every assign_id
// reply for ~150 ms, else (b) probe blocks 2..8 with query_version and identify each
// answer with get_centimeter / get_state. Fills the caller's table (at most capacity
// entries) and records the result for mbuild_block_for_type and the sonar poll.
void mbuild_enumerate(mbuild_module_t *table, size_t capacity);
// Block the last enumeration assigned to `type`, or 0 when not found.
uint8_t mbuild_block_for_type(uint16_t type);

// Pure parser for one assign_id reply frame (F0 BLOCK 10 TYPE_HI TYPE_LO CS F7,
// measured on the robot); mirrored by tests/test_mbuild_enum.py.
bool mbuild_parse_assign_reply(const uint8_t *frame, size_t length, uint16_t *type, uint8_t *block);
