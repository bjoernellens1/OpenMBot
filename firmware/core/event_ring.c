/* SPDX-License-Identifier: MIT */
#include "event_ring.h"

#include <string.h>

int ev_post(ev_ring_t *ring, uint32_t ms, uint8_t severity, const char *text) {
    if (ring->posted > 0) {
        const ev_entry_t *last = &ring->entry[(ring->posted - 1) % EV_RING_SIZE];
        if (last->severity == severity && strncmp(last->text, text, EV_TEXT_BYTES - 1) == 0) {
            return 0;
        }
    }
    ev_entry_t *slot = &ring->entry[ring->posted % EV_RING_SIZE];
    slot->ms = ms;
    slot->severity = severity;
    strncpy(slot->text, text, EV_TEXT_BYTES - 1);
    slot->text[EV_TEXT_BYTES - 1] = '\0';
    ++ring->posted;
    return 1;
}

uint32_t ev_oldest(const ev_ring_t *ring) {
    return ring->posted > EV_RING_SIZE ? ring->posted - EV_RING_SIZE : 0;
}

int ev_get(const ev_ring_t *ring, uint32_t seq, ev_entry_t *out) {
    if (seq >= ring->posted || seq < ev_oldest(ring)) {
        return 0;
    }
    *out = ring->entry[seq % EV_RING_SIZE];
    return 1;
}

unsigned ev_problems(const ev_ring_t *ring, ev_entry_t *out, unsigned max) {
    unsigned count = 0;
    // Newest first, then reversed into oldest-first order.
    ev_entry_t newest_first[EV_RING_SIZE];
    for (uint32_t seq = ring->posted; seq > ev_oldest(ring) && count < max; --seq) {
        const ev_entry_t *entry = &ring->entry[(seq - 1) % EV_RING_SIZE];
        if (entry->severity <= EV_SEV_WARNING) {
            newest_first[count++] = *entry;
        }
    }
    for (unsigned i = 0; i < count; ++i) {
        out[i] = newest_first[count - 1 - i];
    }
    return count;
}
