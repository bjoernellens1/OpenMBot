/* SPDX-License-Identifier: MIT */
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* Pipelined request scheduler and reply matcher for the shared mBuild UART (docs/DRIVERS.md).
 * Pure C, no ESP calls, no allocation: the same file builds on the host for
 * tests/test_mbuild_engine.py. At most one request is outstanding per slot (a slot is one
 * (block, type, command[, port]) header) and at most max_outstanding on the whole bus.
 * Replies are matched by header whenever they arrive; an expired request counts a miss and the
 * slot is retried on its next schedule slot (with an optional back-off for slow modules). */
enum { MBUILD_ENGINE_SLOTS = 5 };  // 4 sensors + the rotating shield power getter slot (mbuild.c)

typedef struct {
    uint8_t header[4];       // block, type hi, type lo/command group, command
    int8_t port;             // required body[4] (encoder port), -1 = none
    uint8_t body_length;     // header + payload + checksum
    bool enabled;            // false: not polled (module pushes, or not present)
    uint32_t period_us;      // minimum spacing between sends
    uint32_t timeout_us;
    uint32_t max_backoff_us; // 0 = retry on the next period; else spacing doubles per miss up to this
    uint32_t late_grace_us;  // fast slot: a reply up to this long after the request is still accepted (0 = none)
    bool priority;           // encoder-class slot: always has bus capacity, low-priority slots yield (see policy)
    // State.
    bool outstanding;
    int64_t due_us, sent_us, late_until_us;
    uint32_t backoff_us;
    uint32_t sent, replies, misses, late;
    uint32_t last_latency_us, max_latency_us;
    uint64_t latency_sum_us;
    uint32_t max_lag_us;     // largest send delay behind the schedule (now - due) since boot
    // Rolling one-second window (mbuild_engine_roll_rates).
    uint32_t snap_replies, snap_misses, snap_sent;
    uint64_t snap_latency_sum_us;
    uint32_t win_max_latency_us, win_max_lag_us;
    uint32_t rate_mhz;           // replies per second x 1000 over the last window
    uint32_t mean_latency_us;    // mean request -> reply latency over the last window
    uint32_t window_max_latency_us, window_max_lag_us, window_misses, window_sent;
} mbuild_slot_t;

typedef struct {
    mbuild_slot_t slot[MBUILD_ENGINE_SLOTS];
    uint8_t outstanding;
    uint8_t max_outstanding;
    // Scheduling policy (all 0 = the plain "earliest due, bus budget left" rule).
    uint8_t reserve;         // bus capacity only priority slots may use: others stop at max_outstanding - reserve
    uint32_t gap_us;         // others start only when no priority slot is outstanding or due within this long
    uint32_t starve_us;      // ... unless they are this overdue (never starve the battery / sonar)
    int64_t rate_window_us;
    // Bus accounting (bytes), with a one-second window for the rates.
    uint32_t tx_bytes, rx_bytes;
    int64_t window_us;
    uint32_t window_tx, window_rx, tx_bps, rx_bps;
} mbuild_engine_t;

void mbuild_engine_init(mbuild_engine_t *e, uint8_t max_outstanding);
void mbuild_engine_set_slot(mbuild_engine_t *e, unsigned i, const uint8_t header[4], int8_t port,
                            uint8_t body_length, uint32_t period_us, uint32_t timeout_us,
                            uint32_t max_backoff_us, int64_t first_due_us);
// Change the header (module moved to another block): drops an outstanding request.
void mbuild_engine_set_header(mbuild_engine_t *e, unsigned i, const uint8_t header[4]);
// Mark a slot as encoder-class (priority) and set the policy for the others (see fields above).
void mbuild_engine_set_priority(mbuild_engine_t *e, unsigned i, bool priority);
void mbuild_engine_set_policy(mbuild_engine_t *e, uint8_t reserve, uint32_t gap_us, uint32_t starve_us);
// Fast slot only: accept a reply this long after the request (until the next request is sent).
void mbuild_engine_set_late_grace(mbuild_engine_t *e, unsigned i, uint32_t grace_us);
// Once per pass: refreshes the per-slot one-second rates, mean latency and window maxima.
void mbuild_engine_roll_rates(mbuild_engine_t *e, int64_t now_us);
void mbuild_engine_enable(mbuild_engine_t *e, unsigned i, bool enabled);
// Forget every outstanding request (after an enumeration flushed the bus).
void mbuild_engine_reset(mbuild_engine_t *e, int64_t now_us);
// Expire timed-out requests; returns a bitmask of the slots that missed.
unsigned mbuild_engine_expire(mbuild_engine_t *e, int64_t now_us);
// Slot to send now (earliest due, not outstanding, bus budget left), or -1.
// extra_outstanding counts requests sent outside the engine (quad colour poll).
int mbuild_engine_next(const mbuild_engine_t *e, int64_t now_us, unsigned extra_outstanding);
void mbuild_engine_sent(mbuild_engine_t *e, unsigned i, int64_t now_us);
// Slot whose request this frame body answers, or -1 (not ours: a push or another module).
// A reply shortly after its timeout still matches (counted as late).
int mbuild_engine_match(mbuild_engine_t *e, const uint8_t *body, size_t length, int64_t now_us);
// Close a slot after its reply was decoded (ok) or rejected by the decoder (a miss).
void mbuild_engine_complete(mbuild_engine_t *e, unsigned i, int64_t now_us, bool ok);
void mbuild_engine_note_tx(mbuild_engine_t *e, size_t bytes, int64_t now_us);
void mbuild_engine_note_rx(mbuild_engine_t *e, size_t bytes, int64_t now_us);
