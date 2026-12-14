/* SPDX-License-Identifier: MIT */
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "mbuild_frames.h"

/* Quad colour sensor (mBuild 0x6320): light output (see native_core.color_light) and colour
 * reads. set_color_report_mode (command 124) makes the module push get_color frames
 * (command 6: four BYTE values) every period_ms; without pushes the driver polls get_color
 * every QUAD_COLOR_POLL_US and the replies take the same parser. The meaning of the four
 * bytes is NOT in the registry: they are exposed raw. Pure state machine, host-testable. */
enum { QUAD_COLOR_DEFAULT_PERIOD_MS = 100, QUAD_COLOR_POLL_US = 100000, QUAD_COLOR_RECONFIGURE_US = 2000000 };

typedef struct {
    uint8_t block;          // 0 = not enumerated: driver idle
    uint8_t mode;
    uint32_t period_ms;
    bool configured;
    int64_t last_config_us;
    int64_t last_push_us;
    int64_t last_poll_us;
    bool poll_pending;      // a get_color query is outstanding: the next frame is its reply
    // Latest sample.
    uint8_t values[4];
    int64_t receipt_us;
    int64_t stamp_us;       // back-dated first byte of the newest frame
    uint32_t sequence;
    // Health.
    uint32_t push_rx, poll_rx, fallbacks, bad_frames;
    bool pushing;
} quad_color_t;

extern quad_color_t g_quad_color;

void quad_color_init(quad_color_t *q);
void quad_color_set_block(quad_color_t *q, uint8_t block);
void quad_color_configure(quad_color_t *q, uint8_t mode, uint32_t period_ms);
// Frame to write now (report-mode configuration, or a get_color poll when pushes are absent);
// returns its length, 0 when there is nothing to send.
size_t quad_color_next_frame(quad_color_t *q, int64_t now_us, uint8_t *out);
bool quad_color_on_frame(quad_color_t *q, const uint8_t *body, size_t length, int64_t now_us,
                         int64_t first_byte_us);
// Latest sample under the driver lock; false when none has arrived.
bool quad_color_read(const quad_color_t *q, uint8_t values[4], int64_t *receipt_us, uint32_t *sequence);
