/* SPDX-License-Identifier: MIT */
// Pure ring of the last robot events (errors, warnings and boot/POST stages). Host-compiled by
// tests/test_visibility.py; events.c adds the lock and the clock. docs/STATUS.md "Visibility".
#pragma once

#include <stdint.h>

enum { EV_TEXT_BYTES = 51, EV_RING_SIZE = 16, EV_PROBLEMS_MAX = 8 };
// MAVLink MAV_SEVERITY values: 2 critical, 3 error, 4 warning, 6 info. "Problems" are severity <= 4.
#define EV_SEV_ERROR 3
#define EV_SEV_WARNING 4
#define EV_SEV_INFO 6

typedef struct {
    uint32_t ms;                 // robot clock when posted
    uint8_t severity;
    char text[EV_TEXT_BYTES];    // at most 50 characters, NUL terminated
} ev_entry_t;

typedef struct {
    ev_entry_t entry[EV_RING_SIZE];
    uint32_t posted;             // total events ever posted; entry i of the history has sequence number i
} ev_ring_t;

// Appends an event; an exact repeat of the newest event (same severity and text) is dropped. Returns true if stored.
int ev_post(ev_ring_t *ring, uint32_t ms, uint8_t severity, const char *text);
// First sequence number still held (older ones were overwritten).
uint32_t ev_oldest(const ev_ring_t *ring);
// Copies event `seq` if it is still held; false otherwise.
int ev_get(const ev_ring_t *ring, uint32_t seq, ev_entry_t *out);
// The last problems (severity <= 4), oldest first, at most `max` of them; returns the count.
unsigned ev_problems(const ev_ring_t *ring, ev_entry_t *out, unsigned max);
