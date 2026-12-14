/* SPDX-License-Identifier: MIT */

#include <string.h>

#include "mbuild_engine.h"

void mbuild_engine_init(mbuild_engine_t *e, uint8_t max_outstanding) {
    memset(e, 0, sizeof(*e));
    e->max_outstanding = max_outstanding;
}

void mbuild_engine_set_slot(mbuild_engine_t *e, unsigned i, const uint8_t header[4], int8_t port,
                            uint8_t body_length, uint32_t period_us, uint32_t timeout_us,
                            uint32_t max_backoff_us, int64_t first_due_us) {
    if (i >= MBUILD_ENGINE_SLOTS) {
        return;
    }
    mbuild_slot_t *s = &e->slot[i];
    memset(s, 0, sizeof(*s));
    memcpy(s->header, header, 4);
    s->port = port;
    s->body_length = body_length;
    s->enabled = true;
    s->period_us = period_us;
    s->timeout_us = timeout_us;
    s->max_backoff_us = max_backoff_us;
    s->due_us = first_due_us;
}

static void drop(mbuild_engine_t *e, mbuild_slot_t *s) {
    if (s->outstanding) {
        s->outstanding = false;
        --e->outstanding;
    }
    s->late_until_us = 0;
}

void mbuild_engine_set_header(mbuild_engine_t *e, unsigned i, const uint8_t header[4]) {
    if (i < MBUILD_ENGINE_SLOTS) {
        drop(e, &e->slot[i]);
        memcpy(e->slot[i].header, header, 4);
    }
}

void mbuild_engine_enable(mbuild_engine_t *e, unsigned i, bool enabled) {
    if (i < MBUILD_ENGINE_SLOTS) {
        e->slot[i].enabled = enabled;
    }
}

void mbuild_engine_reset(mbuild_engine_t *e, int64_t now_us) {
    for (unsigned i = 0; i < MBUILD_ENGINE_SLOTS; ++i) {
        drop(e, &e->slot[i]);
        e->slot[i].backoff_us = 0;
        if (e->slot[i].due_us < now_us) {
            e->slot[i].due_us = now_us;
        }
    }
    e->outstanding = 0;
}

static void miss(mbuild_engine_t *e, mbuild_slot_t *s, int64_t now_us) {
    ++s->misses;
    if (s->max_backoff_us) {
        uint32_t next = s->backoff_us ? s->backoff_us * 2 : s->period_us;
        s->backoff_us = next > s->max_backoff_us ? s->max_backoff_us : next;
        if (s->due_us < now_us + (int64_t)s->backoff_us) {
            s->due_us = now_us + s->backoff_us;
        }
    } else if (s->due_us < now_us + (int64_t)s->period_us) {
        // Fast slots keep no late-reply grace, so wait one period before asking again: a
        // delayed reply then cannot be mistaken for the answer to the new request.
        s->due_us = now_us + s->period_us;
    }
    (void)e;
}

unsigned mbuild_engine_expire(mbuild_engine_t *e, int64_t now_us) {
    unsigned mask = 0;
    for (unsigned i = 0; i < MBUILD_ENGINE_SLOTS; ++i) {
        mbuild_slot_t *s = &e->slot[i];
        if (s->outstanding && now_us - s->sent_us >= (int64_t)s->timeout_us) {
            s->outstanding = false;
            --e->outstanding;
            // Only slow modules (back-off configured) accept a reply after the timeout.
            s->late_until_us = s->max_backoff_us ? s->sent_us + 2 * (int64_t)s->timeout_us : 0;
            miss(e, s, now_us);
            mask |= 1u << i;
        }
    }
    return mask;
}

int mbuild_engine_next(const mbuild_engine_t *e, int64_t now_us, unsigned extra_outstanding) {
    if (e->outstanding + extra_outstanding >= e->max_outstanding) {
        return -1;
    }
    int best = -1;
    for (unsigned i = 0; i < MBUILD_ENGINE_SLOTS; ++i) {
        const mbuild_slot_t *s = &e->slot[i];
        if (s->enabled && s->body_length && !s->outstanding && s->due_us <= now_us
                && (best < 0 || s->due_us < e->slot[best].due_us)) {
            best = (int)i;
        }
    }
    return best;
}

void mbuild_engine_sent(mbuild_engine_t *e, unsigned i, int64_t now_us) {
    mbuild_slot_t *s = &e->slot[i];
    if (!s->outstanding) {
        ++e->outstanding;
    }
    s->outstanding = true;
    s->sent_us = now_us;
    ++s->sent;
    s->due_us += s->period_us;
    if (s->due_us <= now_us) {
        s->due_us = now_us + s->period_us;  // behind schedule: skip, never burst
    }
}

int mbuild_engine_match(mbuild_engine_t *e, const uint8_t *body, size_t length, int64_t now_us) {
    for (unsigned i = 0; i < MBUILD_ENGINE_SLOTS; ++i) {
        mbuild_slot_t *s = &e->slot[i];
        if (!s->body_length || length != s->body_length || memcmp(body, s->header, 4) != 0
                || (s->port >= 0 && body[4] != (uint8_t)s->port)) {
            continue;
        }
        if (s->outstanding) {
            return (int)i;
        }
        if (s->late_until_us && now_us < s->late_until_us) {
            ++s->late;
            s->late_until_us = 0;
            return (int)i;
        }
    }
    return -1;
}

void mbuild_engine_complete(mbuild_engine_t *e, unsigned i, int64_t now_us, bool ok) {
    mbuild_slot_t *s = &e->slot[i];
    if (s->outstanding) {
        s->outstanding = false;
        --e->outstanding;
        s->last_latency_us = (uint32_t)(now_us - s->sent_us);
        if (s->last_latency_us > s->max_latency_us) {
            s->max_latency_us = s->last_latency_us;
        }
    }
    s->late_until_us = 0;
    if (ok) {
        ++s->replies;
        s->backoff_us = 0;
    } else {
        miss(e, s, now_us);
    }
}

static void roll(mbuild_engine_t *e, int64_t now_us) {
    if (e->window_us == 0) {
        e->window_us = now_us;
    }
    int64_t elapsed = now_us - e->window_us;
    if (elapsed >= 1000000) {
        e->tx_bps = (uint32_t)(((uint64_t)e->window_tx * 1000000u) / (uint64_t)elapsed);
        e->rx_bps = (uint32_t)(((uint64_t)e->window_rx * 1000000u) / (uint64_t)elapsed);
        e->window_tx = e->window_rx = 0;
        e->window_us = now_us;
    }
}

void mbuild_engine_note_tx(mbuild_engine_t *e, size_t bytes, int64_t now_us) {
    e->tx_bytes += (uint32_t)bytes;
    e->window_tx += (uint32_t)bytes;
    roll(e, now_us);
}

void mbuild_engine_note_rx(mbuild_engine_t *e, size_t bytes, int64_t now_us) {
    e->rx_bytes += (uint32_t)bytes;
    e->window_rx += (uint32_t)bytes;
    roll(e, now_us);
}
