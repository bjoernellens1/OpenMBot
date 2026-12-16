/* SPDX-License-Identifier: MIT */
// See contact_capture.h and docs/CONTACT.md "Capture".
#include "contact_capture.h"

#include <string.h>

enum { SLOT_EMPTY = 0, SLOT_FILLING = 1, SLOT_READY = 2 };

typedef struct {
    cap_rec_t *rec;
    uint32_t gen;                  // seqlock: odd while the producer writes it
    uint32_t seq;                  // trigger sequence of the window
    uint32_t count;                // records in the window
    uint32_t trigger_index;        // ring index of the trigger sample, and the position of it inside the window
    uint32_t trigger_pos;
    int64_t trigger_us;
    uint8_t state, kind;
} slot_t;

static struct {
    cap_rec_t *ring;
    uint32_t capacity, pos;        // pos: slot of the next record
    uint32_t head;                 // records written; atomic (the reader checks it)
    slot_t slot[CAP_SLOTS];
    uint32_t next_slot, fill_slot, fill_left, trigger_seq;
    uint32_t mark_req;
    cap_stats_t st;
    bool attached;
} cap;

void contact_capture_attach(cap_rec_t *ring, uint32_t capacity, cap_rec_t *slots) {
    memset(&cap, 0, sizeof(cap));
    cap.ring = ring;
    cap.capacity = capacity;
    cap.st.capacity = capacity;
    for (unsigned i = 0; i < CAP_SLOTS; ++i) {
        cap.slot[i].rec = slots + (size_t)i * CAP_WIN;
    }
    cap.attached = ring != 0 && slots != 0 && capacity > CAP_PRE + 2 * CAP_MARGIN;
}

bool contact_capture_attached(void) {
    return cap.attached;
}

void contact_capture_request_mark(void) {
    __atomic_store_n(&cap.mark_req, 1u, __ATOMIC_RELEASE);
}

cap_stats_t contact_capture_stats(void) {
    cap_stats_t s = cap.st;
    s.records = __atomic_load_n(&cap.head, __ATOMIC_ACQUIRE);
    return s;
}

// Trigger: pick the slot (the oldest), copy the last CAP_PRE records ending at the sample just written, then let push() append CAP_POST more.
static void freeze_begin(uint32_t newest_pos, uint32_t newest_index, int64_t t_us, uint8_t kind) {
    slot_t *s = &cap.slot[cap.next_slot];
    const uint32_t id = cap.next_slot;
    cap.next_slot = (cap.next_slot + 1) % CAP_SLOTS;
    if (s->state == SLOT_READY) {
        ++cap.st.slot_overwrites;
    }
    __atomic_store_n(&s->gen, s->gen + 1, __ATOMIC_RELAXED);  // odd: being written
    __atomic_thread_fence(__ATOMIC_RELEASE);
    s->state = SLOT_FILLING;
    uint32_t pre = newest_index + 1 < CAP_PRE ? newest_index + 1 : CAP_PRE;
    if (pre > cap.capacity) {
        pre = cap.capacity;
    }
    uint32_t p = (newest_pos + cap.capacity + 1 - pre) % cap.capacity;
    for (uint32_t i = 0; i < pre; ++i) {
        s->rec[i] = cap.ring[p];
        p = p + 1 == cap.capacity ? 0 : p + 1;
    }
    s->count = pre;
    s->trigger_pos = pre - 1;
    s->trigger_index = newest_index;
    s->trigger_us = t_us;
    s->kind = kind;
    s->seq = ++cap.trigger_seq;
    cap.fill_slot = id;
    cap.fill_left = CAP_POST;
}

static void freeze_end(void) {
    slot_t *s = &cap.slot[cap.fill_slot];
    s->state = SLOT_READY;
    __atomic_store_n(&s->gen, s->gen + 1, __ATOMIC_RELEASE);  // even: stable
}

void contact_capture_push(const cap_rec_t *proto, int64_t t_us, const int16_t a[3], const int16_t g[3], uint8_t flags, uint8_t trigger) {
    if (!cap.attached) {
        return;
    }
    if (__atomic_load_n(&cap.mark_req, __ATOMIC_ACQUIRE)) {
        __atomic_store_n(&cap.mark_req, 0u, __ATOMIC_RELAXED);
        ++cap.st.marks;
        if (trigger == 0) {
            trigger = CAP_KIND_MARK;
        }
        flags |= CAP_F_MARK;
    }
    if (trigger == CAP_KIND_EVENT) {
        flags |= CAP_F_EVENT;
    }
    cap_rec_t *r = &cap.ring[cap.pos];
    r->t_us = t_us;
    r->a[0] = a[0]; r->a[1] = a[1]; r->a[2] = a[2];
    r->g[0] = g[0]; r->g[1] = g[1]; r->g[2] = g[2];
    r->cmd_v_mms = proto->cmd_v_mms; r->cmd_w_mrads = proto->cmd_w_mrads;
    r->wheel_v_mms = proto->wheel_v_mms; r->wheel_w_mrads = proto->wheel_w_mrads;
    r->sonar_mm = proto->sonar_mm; r->sonar_age_ms = proto->sonar_age_ms;
    r->up[0] = proto->up[0]; r->up[1] = proto->up[1]; r->up[2] = proto->up[2];
    r->flags = flags;
    r->kind = trigger;
    cap.st.clipped += (flags & CAP_F_CLIPPED) != 0;
    const uint32_t index = cap.head;
    const uint32_t my_pos = cap.pos;
    cap.pos = cap.pos + 1 == cap.capacity ? 0 : cap.pos + 1;
    __atomic_store_n(&cap.head, index + 1, __ATOMIC_RELEASE);

    if (cap.fill_left > 0) {  // a window is collecting its post-trigger samples
        slot_t *s = &cap.slot[cap.fill_slot];
        s->rec[s->count++] = *r;
        if (--cap.fill_left == 0) {
            freeze_end();
        }
    }
    if (trigger != 0) {
        ++cap.st.triggers;
        if (cap.fill_left > 0) {
            ++cap.st.trigger_dropped;  // a window is still filling: this trigger has no window of its own (the ring still holds it)
        } else {
            freeze_begin(my_pos, index, t_us, trigger);
        }
    }
}

static void put32(uint8_t *p, uint32_t v) {
    p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); p[2] = (uint8_t)(v >> 16); p[3] = (uint8_t)(v >> 24);
}

static void put64(uint8_t *p, uint64_t v) {
    put32(p, (uint32_t)v);
    put32(p + 4, (uint32_t)(v >> 32));
}

uint32_t contact_capture_info(uint8_t *out, int64_t now_us, const uint8_t sha16[16], uint32_t feed_resyncs) {
    const cap_stats_t st = contact_capture_stats();
    uint8_t *p = out;
    *p++ = 1;                      // version
    *p++ = CAP_REC_BYTES;
    *p++ = CAP_SLOTS;
    *p++ = cap.attached ? 1 : 0;
    put32(p, st.capacity); p += 4;
    put32(p, st.records); p += 4;
    put32(p, CAP_PRE); p += 4;
    put32(p, CAP_POST); p += 4;
    put32(p, st.clipped); p += 4;
    put32(p, st.triggers); p += 4;
    put32(p, st.trigger_dropped); p += 4;
    put32(p, st.slot_overwrites); p += 4;
    put32(p, feed_resyncs); p += 4;
    put64(p, (uint64_t)now_us); p += 8;
    memcpy(p, sha16, 16); p += 16;
    for (unsigned i = 0; i < CAP_SLOTS; ++i) {
        const slot_t *s = &cap.slot[i];
        uint32_t gen, count = 0, seq = 0, tidx = 0, tpos = 0;
        int64_t tus = 0;
        uint8_t state = SLOT_EMPTY, kind = 0;
        for (int tries = 0; tries < 4; ++tries) {
            gen = __atomic_load_n(&s->gen, __ATOMIC_ACQUIRE);
            if (gen & 1u) {
                state = SLOT_FILLING;
                break;
            }
            state = s->state; kind = s->kind; count = s->count; seq = s->seq; tidx = s->trigger_index; tpos = s->trigger_pos; tus = s->trigger_us;
            __atomic_thread_fence(__ATOMIC_ACQUIRE);
            if (__atomic_load_n(&s->gen, __ATOMIC_RELAXED) == gen) {
                break;
            }
        }
        *p++ = state;
        *p++ = kind;
        *p++ = (uint8_t)count; *p++ = (uint8_t)(count >> 8);
        put32(p, seq); p += 4;
        put32(p, tidx); p += 4;
        put32(p, tpos); p += 4;  // position of the trigger sample inside the window
        put32(p, (uint32_t)tus); p += 4;  // low 32 bits of the trigger time: the sample record carries the full stamp
    }
    return (uint32_t)(p - out);
}

uint32_t contact_capture_read(uint8_t buffer, uint32_t index, uint32_t max_n, uint8_t *out, uint8_t *flags) {
    *flags = 0;
    if (!cap.attached || max_n == 0) {
        *flags = CAP_R_UNAVAILABLE;
        return 0;
    }
    max_n = max_n > CAP_READ_MAX ? CAP_READ_MAX : max_n;
    if (buffer == 0) {
        const uint32_t head = __atomic_load_n(&cap.head, __ATOMIC_ACQUIRE);
        if (head > cap.capacity - CAP_MARGIN && index < head - (cap.capacity - CAP_MARGIN)) {
            *flags = CAP_R_OVERWRITTEN;
            return 0;
        }
        if (index >= head) {
            return 0;
        }
        uint32_t n = head - index < max_n ? head - index : max_n;
        uint32_t p = index % cap.capacity;
        for (uint32_t i = 0; i < n; ++i) {
            memcpy(out + (size_t)i * CAP_REC_BYTES, &cap.ring[p], CAP_REC_BYTES);
            p = p + 1 == cap.capacity ? 0 : p + 1;
        }
        const uint32_t head2 = __atomic_load_n(&cap.head, __ATOMIC_ACQUIRE);
        if (head2 > cap.capacity - CAP_MARGIN / 2 && index < head2 - (cap.capacity - CAP_MARGIN / 2)) {
            *flags = CAP_R_OVERWRITTEN;  // the writer lapped the region while it was copied
            return 0;
        }
        return n;
    }
    if (buffer > CAP_SLOTS) {
        *flags = CAP_R_UNAVAILABLE;
        return 0;
    }
    const slot_t *s = &cap.slot[buffer - 1];
    const uint32_t gen = __atomic_load_n(&s->gen, __ATOMIC_ACQUIRE);
    if ((gen & 1u) || s->state != SLOT_READY || index >= s->count) {
        *flags = (gen & 1u) || s->state != SLOT_READY ? CAP_R_UNAVAILABLE : 0;
        return 0;
    }
    const uint32_t n = s->count - index < max_n ? s->count - index : max_n;
    memcpy(out, &s->rec[index], (size_t)n * CAP_REC_BYTES);
    __atomic_thread_fence(__ATOMIC_ACQUIRE);
    if (__atomic_load_n(&s->gen, __ATOMIC_RELAXED) != gen) {
        *flags = CAP_R_OVERWRITTEN;
        return 0;
    }
    return n;
}

bool contact_capture_export_allowed(bool lease_active, bool driving) {
    return !lease_active && !driving;
}
