/* SPDX-License-Identifier: MIT */
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "mbuild_frames.h"

/* Ultrasonic distance (mBuild 0x630F). The module is asked once to push get_centimeter
 * replies every period_ms (report mode); the acquisition task parses them from the UART and
 * falls back to request/reply polling when no push arrives within two periods. Pure state
 * machine (no UART, no allocation): tests/test_drivers_push.py builds it on the host. */
enum { ULTRASONIC_DEFAULT_PERIOD_MS = 30, ULTRASONIC_RECONFIGURE_US = 2000000 };

typedef struct {
    uint8_t block;          // 0 = not enumerated: polling at block 1, no report mode
    uint8_t mode;           // MBUILD_REPORT_OFF or MBUILD_REPORT_PERIODIC
    uint32_t period_ms;
    bool configured;        // report-mode frame sent since the last (re)configuration
    int64_t configured_us;
    int64_t last_config_us;
    int64_t last_push_us;   // newest pushed frame (0 = none since configuration)
    // Newest unconsumed pushed sample.
    bool pending;
    mbuild_result_t result;
    int32_t millimeters;
    int64_t receipt_us;
    int64_t stamp_us;       // acquisition time: first byte minus half the echo flight time
    // Health.
    uint32_t push_rx, fallbacks, bad_frames, no_echo;
    bool pushing;           // last decision: push in use
} ultrasonic_t;

extern ultrasonic_t g_ultrasonic;

void ultrasonic_init(ultrasonic_t *u);
// New enumeration result (block 0 = not found). Re-arms the report-mode configuration.
void ultrasonic_set_block(ultrasonic_t *u, uint8_t block);
// mode 0 disables push (polling only), 1 requests periodic push.
void ultrasonic_configure(ultrasonic_t *u, uint8_t mode, uint32_t period_ms);
// Returns the report-mode frame length to send now (0 = nothing to send): first time after
// enumeration or configure(), and again every ULTRASONIC_RECONFIGURE_US while pushes are absent.
size_t ultrasonic_config_frame(ultrasonic_t *u, int64_t now_us, uint8_t *out);
// Offer one complete frame body from the UART stream; true when it was an ultrasonic reply
// at this driver's block (stored as the pending push sample).
bool ultrasonic_on_frame(ultrasonic_t *u, const uint8_t *body, size_t length, int64_t now_us,
                         int64_t first_byte_us);
// True while pushes arrive: a push within two periods after configuration. Records fallbacks.
bool ultrasonic_push_active(ultrasonic_t *u, int64_t now_us);
// Take the pending push sample, if any.
bool ultrasonic_take(ultrasonic_t *u, mbuild_result_t *result, int32_t *millimeters, int64_t *receipt_us,
                     int64_t *stamp_us);
