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

void mbuild_engine_set_priority(mbuild_engine_t *e, unsigned i, bool priority) {
    if (i < MBUILD_ENGINE_SLOTS) {
        e->slot[i].priority = priority;
    }
}

void mbuild_engine_set_policy(mbuild_engine_t *e, uint8_t reserve, uint32_t gap_us, uint32_t starve_us) {
    e->reserve = reserve;
    e->gap_us = gap_us;
    e->starve_us = starve_us;
}

void mbuild_engine_set_late_grace(mbuild_engine_t *e, unsigned i, uint32_t grace_us) {
    if (i < MBUILD_ENGINE_SLOTS) {
        e->slot[i].late_grace_us = grace_us;
    }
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
    } else if (s->timeout_us >= s->period_us && s->due_us < now_us + (int64_t)s->period_us) {
        // A timeout as long as the period: wait one more period before asking again, so a delayed
        // reply cannot be mistaken for the answer to the new request. A shorter timeout (encoders)
        // keeps the schedule: the next request is due before any plausible late reply matters.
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
            // Slow modules (back-off configured) accept a reply after the timeout; fast ones only with an
            // explicit grace (cleared when the next request is sent).
            s->late_until_us = s->max_backoff_us ? s->sent_us + 2 * (int64_t)s->timeout_us
                : s->late_grace_us ? s->sent_us + (int64_t)s->timeout_us + (int64_t)s->late_grace_us : 0;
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
    // Low-priority load (non-priority slots plus requests sent outside the engine) and the nearest
    // moment a priority slot needs the bus.
    unsigned low_outstanding = extra_outstanding;
    bool priority_busy = false;
    int64_t priority_due_us = INT64_MAX;
    for (unsigned i = 0; i < MBUILD_ENGINE_SLOTS; ++i) {
        const mbuild_slot_t *s = &e->slot[i];
        if (s->priority) {
            if (s->enabled && s->body_length) {
                priority_busy = priority_busy || s->outstanding;
                priority_due_us = s->due_us < priority_due_us ? s->due_us : priority_due_us;
            }
        } else if (s->outstanding) {
            ++low_outstanding;
        }
    }
    const bool low_limited = e->reserve != 0 && low_outstanding + e->reserve >= e->max_outstanding;
    int best = -1;
    for (unsigned i = 0; i < MBUILD_ENGINE_SLOTS; ++i) {
        const mbuild_slot_t *s = &e->slot[i];
        if (!(s->enabled && s->body_length && !s->outstanding && s->due_us <= now_us)
                || (best >= 0 && s->due_us >= e->slot[best].due_us)) {
            continue;
        }
        if (!s->priority) {
            const bool starved = e->starve_us != 0 && now_us - s->due_us >= (int64_t)e->starve_us;
            if (low_limited && !starved) {
                continue;
            }
            // Gap rule: send low-priority requests only right after the encoders were served, never
            // while one is in flight or about to be due.
            if (e->gap_us != 0 && priority_due_us != INT64_MAX && !starved
                    && (priority_busy || priority_due_us - now_us < (int64_t)e->gap_us)) {
                continue;
            }
        }
        best = (int)i;
    }
    return best;
}

void mbuild_engine_sent(mbuild_engine_t *e, unsigned i, int64_t now_us) {
    mbuild_slot_t *s = &e->slot[i];
    if (!s->outstanding) {
        ++e->outstanding;
    }
    s->outstanding = true;
    s->late_until_us = 0;  // a new request closes the late-reply window of the previous one
    s->sent_us = now_us;
    ++s->sent;
    if (now_us > s->due_us && (uint64_t)(now_us - s->due_us) > s->max_lag_us) {
        s->max_lag_us = (uint32_t)(now_us - s->due_us);
    }
    if (now_us > s->due_us && (uint64_t)(now_us - s->due_us) > s->win_max_lag_us) {
        s->win_max_lag_us = (uint32_t)(now_us - s->due_us);
    }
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
        s->latency_sum_us += ok ? s->last_latency_us : 0;
        if (s->last_latency_us > s->max_latency_us) {
            s->max_latency_us = s->last_latency_us;
        }
        if (s->last_latency_us > s->win_max_latency_us) {
            s->win_max_latency_us = s->last_latency_us;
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

void mbuild_engine_roll_rates(mbuild_engine_t *e, int64_t now_us) {
    if (e->rate_window_us == 0) {
        e->rate_window_us = now_us;
    }
    const int64_t elapsed = now_us - e->rate_window_us;
    if (elapsed < 1000000) {
        return;
    }
    for (unsigned i = 0; i < MBUILD_ENGINE_SLOTS; ++i) {
        mbuild_slot_t *s = &e->slot[i];
        const uint32_t replies = s->replies - s->snap_replies;
        s->rate_mhz = (uint32_t)(((uint64_t)replies * 1000000000u) / (uint64_t)elapsed);
        s->mean_latency_us = replies ? (uint32_t)((s->latency_sum_us - s->snap_latency_sum_us) / replies) : 0;
        s->window_misses = s->misses - s->snap_misses;
        s->window_sent = s->sent - s->snap_sent;
        s->window_max_latency_us = s->win_max_latency_us;
        s->window_max_lag_us = s->win_max_lag_us;
        s->snap_replies = s->replies;
        s->snap_misses = s->misses;
        s->snap_sent = s->sent;
        s->snap_latency_sum_us = s->latency_sum_us;
        s->win_max_latency_us = s->win_max_lag_us = 0;
    }
    e->rate_window_us = now_us;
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
