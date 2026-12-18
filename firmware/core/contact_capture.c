/* SPDX-License-Identifier: MIT */
// See contact_capture.h and docs/CONTACT.md "Capture".
#include "contact_capture.h"

#include <string.h>

enum { SLOT_EMPTY = 0, SLOT_FILLING = 1, SLOT_READY = 2 };

typedef struct {
    cap_rec_t *rec;
    uint32_t gen;                  // seqlock: odd while the producer writes it
    uint32_t seq;                  // identity: the trigger sequence assigned at the freeze, different on every reuse
    uint32_t count;                // records in the window (valid when READY)
    uint32_t trigger_index;        // ring index of the trigger sample, and the position of it inside the window
    uint32_t trigger_pos;
    uint32_t pre, pre_done, src_pos;  // pre-trigger records to copy, copied so far, ring position of the next one
    uint32_t post_n;
    int64_t trigger_us;
    uint8_t state, kind;
} slot_t;

static struct {
    cap_rec_t *ring;
    uint32_t capacity, pos;        // pos: slot of the next record
    uint32_t head;                 // records written; atomic (the reader checks it)
    slot_t slot[CAP_SLOTS];
    uint32_t next_slot, fill_slot, fill_left, trigger_seq;
    bool copying;
    uint32_t mark_req;
    cap_stats_t st;
    cap_timing_t timing;
    uint32_t (*tick)(void);
    uint8_t status;
} cap;

void contact_capture_attach(cap_rec_t *ring, uint32_t capacity, cap_rec_t *slots, uint32_t (*tick)(void), uint32_t tick_hz) {
    memset(&cap, 0, sizeof(cap));
    cap.tick = tick;
    cap.timing.tick_hz = tick ? tick_hz : 0;
    if (ring == 0) {
        cap.status = CAP_ATTACH_NO_RING;
    } else if (slots == 0) {
        cap.status = CAP_ATTACH_NO_WINDOWS;
    } else if (capacity < 2 * CAP_PRE) {
        cap.status = CAP_ATTACH_BAD_CAPACITY;
    } else {
        cap.ring = ring;
        cap.capacity = capacity;
        cap.st.capacity = capacity;
        for (unsigned i = 0; i < CAP_SLOTS; ++i) {
            cap.slot[i].rec = slots + (size_t)i * CAP_WIN;
        }
        cap.status = CAP_ATTACH_OK;
    }
}

bool contact_capture_attached(void) {
    return cap.status == CAP_ATTACH_OK;
}

uint8_t contact_capture_attach_status(void) {
    return cap.status;
}

void contact_capture_request_mark(void) {
    __atomic_store_n(&cap.mark_req, 1u, __ATOMIC_RELEASE);
}

cap_stats_t contact_capture_stats(void) {
    cap_stats_t s = cap.st;
    s.records = __atomic_load_n(&cap.head, __ATOMIC_ACQUIRE);
    return s;
}

// Trigger: bookkeeping only. The pre-trigger part is copied from the ring a few records per later sample (CAP_COPY_PER_SAMPLE), so a trigger never
// costs the IMU task a bulk copy; the ring keeps those records for far longer than the copy takes.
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
    s->pre = pre;
    s->pre_done = 0;
    s->src_pos = (newest_pos + cap.capacity + 1 - pre) % cap.capacity;
    s->post_n = 0;
    s->count = 0;
    s->trigger_pos = pre - 1;
    s->trigger_index = newest_index;
    s->trigger_us = t_us;
    s->kind = kind;
    s->seq = ++cap.trigger_seq;
    cap.fill_slot = id;
    cap.fill_left = CAP_POST;
    cap.copying = true;
}

static void freeze_end(void) {
    slot_t *s = &cap.slot[cap.fill_slot];
    s->count = s->pre + CAP_POST;
    s->state = SLOT_READY;
    __atomic_store_n(&s->gen, s->gen + 1, __ATOMIC_RELEASE);  // even: stable
}

void contact_capture_push(const cap_rec_t *proto, int64_t t_us, const int16_t a[3], const int16_t g[3], uint8_t flags, uint8_t trigger) {
    if (cap.status != CAP_ATTACH_OK) {
        return;
    }
    const uint32_t tick0 = cap.tick ? cap.tick() : 0;
    uint32_t copied = 0;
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

    if (cap.copying) {  // the pre-trigger part of the window being frozen, a bounded slice per sample
        slot_t *s = &cap.slot[cap.fill_slot];
        uint32_t n = s->pre - s->pre_done;
        n = n > CAP_COPY_PER_SAMPLE ? CAP_COPY_PER_SAMPLE : n;
        for (uint32_t i = 0; i < n; ++i) {
            s->rec[s->pre_done + i] = cap.ring[s->src_pos];
            s->src_pos = s->src_pos + 1 == cap.capacity ? 0 : s->src_pos + 1;
        }
        s->pre_done += n;
        copied = n;
        cap.copying = s->pre_done < s->pre;
    }
    if (cap.fill_left > 0) {  // post-trigger samples (the trigger sample itself is the last of the pre part: freeze_begin runs below)
        slot_t *s = &cap.slot[cap.fill_slot];
        s->rec[s->pre + s->post_n++] = *r;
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
    if (cap.tick) {
        const uint32_t dt = cap.tick() - tick0;
        cap_timing_t *t = &cap.timing;
        t->push_max_ticks = dt > t->push_max_ticks ? dt : t->push_max_ticks;
        t->copy_max_records = copied > t->copy_max_records ? copied : t->copy_max_records;
        if (trigger != 0) {
            t->trigger_last_ticks = dt;
            t->trigger_max_ticks = dt > t->trigger_max_ticks ? dt : t->trigger_max_ticks;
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

uint32_t contact_capture_info(uint8_t *out, int64_t now_us, const uint8_t sha16[16], const cap_timing_t *ft, const cap_source_t *src,
    const cap_imu_info_t *imu) {
    const cap_stats_t st = contact_capture_stats();
    uint8_t *p = out;
    *p++ = 3;                      // version
    *p++ = CAP_REC_BYTES;
    *p++ = CAP_SLOTS;
    *p++ = cap.status;
    put32(p, st.capacity); p += 4;
    put32(p, st.records); p += 4;
    put32(p, CAP_PRE); p += 4;
    put32(p, CAP_POST); p += 4;
    put32(p, st.clipped); p += 4;
    put32(p, st.triggers); p += 4;
    put32(p, st.trigger_dropped); p += 4;
    put32(p, st.slot_overwrites); p += 4;
    put32(p, ft ? ft->resyncs : 0); p += 4;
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
    cap_timing_t t = cap.timing;           // producer-side counters, then the feed's burst timing
    if (ft) {
        t.bursts = ft->bursts; t.burst_dt_min_us = ft->burst_dt_min_us; t.burst_dt_max_us = ft->burst_dt_max_us;
        t.burst_dt_mean_us = ft->burst_dt_mean_us; t.stamp_err_min_us = ft->stamp_err_min_us; t.stamp_err_max_us = ft->stamp_err_max_us;
        t.stamp_err_abs_mean_us = ft->stamp_err_abs_mean_us; t.samples = ft->samples; t.resyncs = ft->resyncs;
    }
    const uint32_t tv[14] = {t.tick_hz, t.push_max_ticks, t.trigger_last_ticks, t.trigger_max_ticks, t.copy_max_records, t.bursts,
        t.burst_dt_min_us, t.burst_dt_max_us, t.burst_dt_mean_us, (uint32_t)t.stamp_err_min_us, (uint32_t)t.stamp_err_max_us,
        t.stamp_err_abs_mean_us, t.samples, t.resyncs};
    for (unsigned i = 0; i < 14; ++i) {
        put32(p, tv[i]); p += 4;
    }
    cap_source_t zs;
    memset(&zs, 0, sizeof(zs));
    const cap_source_t *sv = src ? src : &zs;
    const uint32_t sw[CAP_SRC_WORDS] = {sv->current, sv->fifo_samples, sv->direct_samples, sv->mode_switches, sv->last_switch_ms, sv->direct_gaps,
        sv->direct_big_gaps, sv->direct_nonmonotonic, sv->direct_dt_min_us, sv->direct_dt_max_us, sv->direct_dt_mean_us, sv->direct_rate_mhz,
        sv->fifo_rate_mhz};
    for (unsigned i = 0; i < CAP_SRC_WORDS; ++i) {
        put32(p, sw[i]); p += 4;
    }
    cap_imu_info_t zi;
    memset(&zi, 0, sizeof(zi));
    const cap_imu_info_t *iv = imu ? imu : &zi;
    const uint8_t b8[16] = {iv->mode, iv->fifo_stage, iv->check_verdict, iv->check_reason, iv->burst_packets, iv->read_mode_req, iv->gyro_valid,
        iv->retry_state, iv->who_am_i, iv->gyro_cfg, iv->accel_cfg, iv->low_power, iv->direct_burst_regs, iv->head_valid, 0, 0};
    memcpy(p, b8, 16); p += 16;
    *p++ = (uint8_t)iv->fifo_stage_count; *p++ = (uint8_t)(iv->fifo_stage_count >> 8);
    *p++ = (uint8_t)iv->fifo_count_max; *p++ = (uint8_t)(iv->fifo_count_max >> 8);
    const uint32_t w32[12] = {iv->fifo_attempts, iv->fifo_retries, iv->fifo_deferrals, iv->retry_in_ms, iv->last_attempt_age_ms, iv->i2c_errors,
        iv->reinits, iv->configure_failures, (uint32_t)iv->last_i2c_error, iv->last_i2c_reg, iv->configured_rate_mhz, iv->driver_rate_mhz};
    for (unsigned i = 0; i < 12; ++i) {
        put32(p, w32[i]); p += 4;
    }
    for (unsigned i = 0; i < CAP_IMU_SNAPS; ++i) {
        *p++ = (uint8_t)iv->snap[i].attempt; *p++ = (uint8_t)(iv->snap[i].attempt >> 8);
        *p++ = (uint8_t)iv->snap[i].ok_mask; *p++ = (uint8_t)(iv->snap[i].ok_mask >> 8);
        put32(p, iv->snap[i].t_ms); p += 4;
        memcpy(p, iv->snap[i].reg, CAP_IMU_REGS); p += CAP_IMU_REGS;
    }
    memcpy(p, iv->head, 16); p += 16;
    return (uint32_t)(p - out);
}

uint32_t contact_capture_read(uint8_t buffer, uint32_t index, uint32_t max_n, uint32_t expect_seq, uint8_t *out, uint8_t *flags, uint32_t *seq) {
    *flags = 0;
    *seq = 0;
    if (cap.status != CAP_ATTACH_OK || max_n == 0) {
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
    if ((gen & 1u) || s->state != SLOT_READY) {
        *flags = CAP_R_UNAVAILABLE;
        return 0;
    }
    *seq = s->seq;
    if (s->seq != expect_seq) {
        *flags = CAP_R_OVERWRITTEN;  // the window was reused since the reader looked: it must discard what it has
        return 0;
    }
    if (index >= s->count) {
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
