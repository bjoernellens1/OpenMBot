/* SPDX-License-Identifier: MIT */
// See contact_feed.h and docs/CONTACT.md.
#include "contact_feed.h"

#include "contact_capture.h"

#include <string.h>

#define G_MS2 9.80665f
#define DEG_TO_RAD 0.017453292519943295f
#define GYRO_Z_SIGN 1.0f           // estimation.h: chip +Z rotation is counter-clockwise
#define WHEEL_FRESH_US 100000      // the wheel pair arrives at 50 Hz and is held between pairs
#define SEQ_TRIES 4
#define CLOCK_JUMP_US 2500         // half a sample period: a larger disagreement means samples were lost
#define SLEW_MAX_US 250
#define DIRECT_GAP_US 15000        // a direct interval above this is a late or lost read (nominal 10 ms)
#define DIRECT_BIG_GAP_US 50000    // contact_logic.c MAX_GAP_S: the detector restarts
#define RATE_WINDOW_US 1000000

typedef struct {
    uint32_t seq;
    contact_ctx_t v;
} ctx_slot_t;

typedef struct {
    uint32_t seq;
    contact_wire_event_t v;
} event_slot_t;

typedef struct {
    contact_t c;
    contact_ctx_t ctx;             // the copy used for the current burst
    float a_scale, g_scale, ax_full, up_g[3];
    float cmd_v, cmd_w, wheel_v, wheel_w, sonar_m, sonar_age_s, bias;
    bool wheel_fresh, up_valid;
    cap_rec_t proto;               // per-burst part of a capture record
    int64_t t_next, period_us;
    bool clock_ok;
    float range_ms2;
    uint32_t event_seq;
    contact_feed_stats_t stats;
    int64_t last_newest_us;
    uint64_t dt_sum, err_abs_sum;
    uint32_t dt_min, dt_max, dt_n;
    int32_t err_min, err_max;
    cap_source_t src;              // acquisition source evidence (counters; rates and the direct interval stats are derived on read)
    int64_t d_last_us;             // previous direct read (0 = none since the last switch)
    uint64_t d_dt_sum;
    uint32_t d_dt_n;
    int64_t rate_t0[3];            // per source (CAP_SRC_*): start of the current rate window and the samples counted in it
    uint32_t rate_n[3];
} feed_t;

static ctx_slot_t ctx_slot;
static event_slot_t event_slot;
static feed_t feed;

static int16_t to_i16(float v) {
    return v >= 32767.0f ? 32767 : (v <= -32768.0f ? -32768 : (int16_t)v);
}

void contact_feed_init(void) {
    memset(&ctx_slot, 0, sizeof(ctx_slot));
    memset(&event_slot, 0, sizeof(event_slot));
    memset(&feed, 0, sizeof(feed));
    contact_reset(&feed.c);
}

void contact_feed_ctx_publish(const contact_ctx_t *ctx) {
    const uint32_t s = __atomic_load_n(&ctx_slot.seq, __ATOMIC_RELAXED);
    __atomic_store_n(&ctx_slot.seq, s + 1, __ATOMIC_RELAXED);
    __atomic_thread_fence(__ATOMIC_RELEASE);
    ctx_slot.v = *ctx;
    __atomic_store_n(&ctx_slot.seq, s + 2, __ATOMIC_RELEASE);
}

static bool ctx_read(contact_ctx_t *out) {
    for (int i = 0; i < SEQ_TRIES; ++i) {
        const uint32_t s0 = __atomic_load_n(&ctx_slot.seq, __ATOMIC_ACQUIRE);
        if (s0 & 1u) {
            continue;
        }
        *out = ctx_slot.v;
        __atomic_thread_fence(__ATOMIC_ACQUIRE);
        if (__atomic_load_n(&ctx_slot.seq, __ATOMIC_RELAXED) == s0) {
            return s0 != 0;
        }
    }
    return false;
}

static void publish_event(const contact_event_t *e) {
    contact_wire_event_t w;
    w.seq = ++feed.event_seq;
    w.time_us = e->onset_us;
    w.detect_us = e->detect_us;
    w.direction = (uint8_t)e->dir;
    w.sonar_state = (uint8_t)e->sonar;
    w.flags = (uint8_t)e->flags;
    w.peak_decel = e->peak_decel;
    w.jerk = e->jerk;
    w.dv = e->dv;
    w.confidence = e->confidence;
    w.sonar_range = e->sonar_m;
    w.speed = e->speed_mps;
    const uint32_t s = __atomic_load_n(&event_slot.seq, __ATOMIC_RELAXED);
    __atomic_store_n(&event_slot.seq, s + 1, __ATOMIC_RELAXED);
    __atomic_thread_fence(__ATOMIC_RELEASE);
    event_slot.v = w;
    __atomic_store_n(&event_slot.seq, s + 2, __ATOMIC_RELEASE);
}

bool contact_feed_event_read(contact_wire_event_t *out) {
    for (int i = 0; i < SEQ_TRIES; ++i) {
        const uint32_t s0 = __atomic_load_n(&event_slot.seq, __ATOMIC_ACQUIRE);
        if (s0 & 1u) {
            continue;
        }
        *out = event_slot.v;
        __atomic_thread_fence(__ATOMIC_ACQUIRE);
        if (__atomic_load_n(&event_slot.seq, __ATOMIC_RELAXED) == s0) {
            return s0 != 0 && out->seq != 0;
        }
    }
    return false;
}

static void detector_reset(feed_t *f) {
    contact_reset(&f->c);
    contact_set_range(&f->c, f->range_ms2);
}

static void set_scales(feed_t *f, float accel_lsb_per_g, float gyro_lsb_per_dps) {
    f->a_scale = G_MS2 / accel_lsb_per_g;
    f->g_scale = DEG_TO_RAD / gyro_lsb_per_dps;
    const float range = 32768.0f * f->a_scale;
    if (range != f->range_ms2) {
        f->range_ms2 = range;
        contact_set_range(&f->c, range);
    }
}

// Detector context for the samples that follow (shared by the FIFO burst and the direct read).
static void load_ctx(feed_t *f, int64_t newest_us, uint32_t cmd_word) {
    if (!ctx_read(&f->ctx)) {
        ++f->stats.ctx_misses;  // keep the previous copy (zero before the first publish: up_valid false)
    }
    const contact_ctx_t *x = &f->ctx;
    f->up_valid = x->up_valid;
    f->up_g[0] = x->up[0] * G_MS2;
    f->up_g[1] = x->up[1] * G_MS2;
    f->up_g[2] = x->up[2] * G_MS2;
    f->bias = x->bias_rps;
    f->wheel_fresh = x->wheel_valid && newest_us - x->wheel_us <= WHEEL_FRESH_US;
    f->wheel_v = x->wheel_v_mps;
    f->wheel_w = x->wheel_w_rps;
    f->sonar_m = x->sonar_us != 0 ? x->sonar_m : 0.0f;
    const int64_t age = newest_us - x->sonar_us;
    f->sonar_age_s = x->sonar_us != 0 && age > 0 ? (float)age * 1e-6f : 0.0f;
    f->proto.cmd_v_mms = (int16_t)(cmd_word & 0xFFFFu);
    f->proto.cmd_w_mrads = (int16_t)(cmd_word >> 16);
    f->proto.wheel_v_mms = to_i16(x->wheel_v_mps * 1000.0f);
    f->proto.wheel_w_mrads = to_i16(x->wheel_w_rps * 1000.0f);
    f->proto.sonar_mm = (uint16_t)(f->sonar_m > 0.0f ? (f->sonar_m < 65.0f ? f->sonar_m * 1000.0f : 65000.0f) : 0.0f);
    f->proto.sonar_age_ms = (uint16_t)(f->sonar_age_s < 65.0f ? f->sonar_age_s * 1000.0f : 65000.0f);
    f->proto.up[0] = to_i16(x->up[0] * 16384.0f);
    f->proto.up[1] = to_i16(x->up[1] * 16384.0f);
    f->proto.up[2] = to_i16(x->up[2] * 16384.0f);
    f->cmd_v = (float)(int16_t)(cmd_word & 0xFFFFu) * 0.001f;
    f->cmd_w = (float)(int16_t)(cmd_word >> 16) * 0.001f;
}

// A change of acquisition source (FIFO grid <-> direct reads) restarts the detector and the FIFO sample clock: the two streams are never joined.
static void source_switch(feed_t *f, uint32_t to, int64_t t_us) {
    if (f->src.current == to) {
        return;
    }
    if (f->src.current != CAP_SRC_NONE) {
        ++f->src.mode_switches;
        f->src.last_switch_ms = (uint32_t)(t_us / 1000);
    }
    f->src.current = to;
    detector_reset(f);
    f->clock_ok = false;
    f->last_newest_us = 0;
    f->d_last_us = 0;
    f->rate_t0[to] = 0;
    f->rate_n[to] = 0;
}

static void rate_note(feed_t *f, uint32_t source, int64_t t_us, uint32_t *rate_mhz) {
    if (f->rate_t0[source] == 0) {
        f->rate_t0[source] = t_us;
        f->rate_n[source] = 0;
        return;
    }
    ++f->rate_n[source];
    const int64_t span = t_us - f->rate_t0[source];
    if (span >= RATE_WINDOW_US) {
        *rate_mhz = (uint32_t)((uint64_t)f->rate_n[source] * 1000000000ull / (uint64_t)span);
        f->rate_t0[source] = t_us;
        f->rate_n[source] = 0;
    }
}

void contact_feed_begin(int64_t newest_us, int32_t period_ns, uint32_t samples, float accel_lsb_per_g, float gyro_lsb_per_dps,
    uint32_t cmd_word) {
    feed_t *f = &feed;
    if (!(accel_lsb_per_g > 0.0f) || !(gyro_lsb_per_dps > 0.0f) || samples == 0) {
        f->clock_ok = false;
        f->up_valid = false;
        return;
    }
    source_switch(f, CAP_SRC_FIFO, newest_us);
    set_scales(f, accel_lsb_per_g, gyro_lsb_per_dps);
    load_ctx(f, newest_us, cmd_word);

    // Sample clock: a uniform, monotonic grid slewed toward the batch times. The detector integrates over dt and resets on a step back,
    // so the raw per-batch times (which carry the stamp jitter) are not used directly.
    int64_t period = ((int64_t)period_ns + 500) / 1000;
    if (period < 3500 || period > 6500) {
        period = 5000;
    }
    f->period_us = period;
    const int64_t first = newest_us - (int64_t)(samples - 1) * period;
    if (f->last_newest_us != 0 && newest_us > f->last_newest_us) {   // timing evidence: arrival interval of the bursts on the device clock
        const uint32_t dt = (uint32_t)(newest_us - f->last_newest_us);
        f->dt_min = f->dt_n == 0 || dt < f->dt_min ? dt : f->dt_min;
        f->dt_max = dt > f->dt_max ? dt : f->dt_max;
        f->dt_sum += dt;
        ++f->dt_n;
    }
    f->last_newest_us = newest_us;
    if (!f->clock_ok) {
        f->t_next = first;
        f->clock_ok = true;
    } else {
        const int64_t err = first - f->t_next;
        if (err < 100000 && err > -100000) {
            const int32_t e32 = (int32_t)err;
            f->err_min = e32 < f->err_min ? e32 : f->err_min;
            f->err_max = e32 > f->err_max ? e32 : f->err_max;
            f->err_abs_sum += (uint64_t)(e32 < 0 ? -e32 : e32);
        }
        if (err > CLOCK_JUMP_US || err < -CLOCK_JUMP_US) {
            detector_reset(f);
            ++f->stats.resyncs;
            f->t_next = first;
        } else {
            int64_t adj = err / 8;
            adj = adj > SLEW_MAX_US ? SLEW_MAX_US : (adj < -SLEW_MAX_US ? -SLEW_MAX_US : adj);
            f->t_next += adj;
        }
    }
}

// One sample into the detector and the capture ring at device time t. src_flag = CAP_F_DIRECT for a direct read, 0 for the FIFO.
static void feed_one(feed_t *f, int64_t t, const int16_t a[3], const int16_t g[3], uint8_t src_flag) {
    ++f->stats.samples;
    const bool clipped = a[0] >= 32767 || a[0] <= -32768 || a[1] >= 32767 || a[1] <= -32768 || a[2] >= 32767 || a[2] <= -32768;
    f->stats.clipped += clipped;
    uint8_t trigger = 0;
    if (!f->up_valid) {
        ++f->stats.skipped_no_up;
    } else {
        contact_in_t in;
        in.t_us = t;
        in.ax = (float)a[0] * f->a_scale - f->up_g[0];
        in.ay = (float)a[1] * f->a_scale - f->up_g[1];
        in.az = (float)a[2] * f->a_scale - f->up_g[2];
        in.gz_rps = GYRO_Z_SIGN * (float)g[2] * f->g_scale - f->bias;
        in.up_x = f->up_g[0] * (1.0f / G_MS2);
        in.up_y = f->up_g[1] * (1.0f / G_MS2);
        in.up_z = f->up_g[2] * (1.0f / G_MS2);
        in.up_valid = true;
        in.cmd_v_mps = f->cmd_v;
        in.cmd_w_rps = f->cmd_w;
        in.wheel_v_mps = f->wheel_v;
        in.wheel_w_rps = f->wheel_w;
        in.wheel_fresh = f->wheel_fresh;
        in.sonar_m = f->sonar_m;
        in.sonar_age_s = f->sonar_age_s;
        in.clipped = clipped;
        contact_event_t e;
        if (contact_step(&f->c, &in, &e)) {
            publish_event(&e);
            trigger = CAP_KIND_EVENT;
        }
    }
    contact_capture_push(&f->proto, t, a, g,
        (uint8_t)((f->up_valid ? CAP_F_UP_VALID : 0) | (f->wheel_fresh ? CAP_F_WHEEL_FRESH : 0) | (clipped ? CAP_F_CLIPPED : 0) | src_flag), trigger);
}

void contact_feed_sample(const int16_t a[3], const int16_t g[3]) {
    feed_t *f = &feed;
    if (!f->clock_ok) {
        return;
    }
    const int64_t t = f->t_next;
    f->t_next += f->period_us;
    ++f->src.fifo_samples;
    rate_note(f, CAP_SRC_FIFO, t, &f->src.fifo_rate_mhz);
    feed_one(f, t, a, g, 0);
}

void contact_feed_direct_sample(int64_t t_us, float accel_lsb_per_g, float gyro_lsb_per_dps, uint32_t cmd_word, const int16_t a[3],
    const int16_t g[3]) {
    feed_t *f = &feed;
    if (!(accel_lsb_per_g > 0.0f) || !(gyro_lsb_per_dps > 0.0f)) {
        return;
    }
    source_switch(f, CAP_SRC_DIRECT, t_us);
    set_scales(f, accel_lsb_per_g, gyro_lsb_per_dps);
    load_ctx(f, t_us, cmd_word);
    if (f->d_last_us != 0) {  // the interval between two reads on the device clock; the detector takes its dt from the same stamps
        const int64_t dt = t_us - f->d_last_us;
        if (dt <= 0) {
            ++f->src.direct_nonmonotonic;
        } else {
            const uint32_t d = dt > 0xFFFFFFFFll ? 0xFFFFFFFFu : (uint32_t)dt;
            f->src.direct_dt_min_us = f->d_dt_n == 0 || d < f->src.direct_dt_min_us ? d : f->src.direct_dt_min_us;
            f->src.direct_dt_max_us = d > f->src.direct_dt_max_us ? d : f->src.direct_dt_max_us;
            f->d_dt_sum += d;
            ++f->d_dt_n;
            f->src.direct_gaps += dt > DIRECT_GAP_US;
            if (dt > DIRECT_BIG_GAP_US) {
                ++f->src.direct_big_gaps;
                ++f->stats.resyncs;
            }
        }
    }
    f->d_last_us = t_us;
    ++f->src.direct_samples;
    rate_note(f, CAP_SRC_DIRECT, t_us, &f->src.direct_rate_mhz);
    feed_one(f, t_us, a, g, CAP_F_DIRECT);
}

contact_feed_stats_t contact_feed_stats(void) {
    return feed.stats;
}

void contact_feed_timing(cap_timing_t *t) {
    const feed_t *f = &feed;
    memset(t, 0, sizeof(*t));
    t->bursts = f->dt_n;
    t->burst_dt_min_us = f->dt_min;
    t->burst_dt_max_us = f->dt_max;
    t->burst_dt_mean_us = f->dt_n ? (uint32_t)(f->dt_sum / f->dt_n) : 0;
    t->stamp_err_min_us = f->err_min;
    t->stamp_err_max_us = f->err_max;
    t->stamp_err_abs_mean_us = f->dt_n ? (uint32_t)(f->err_abs_sum / f->dt_n) : 0;
    t->samples = f->stats.samples;
    t->resyncs = f->stats.resyncs;
}

void contact_feed_source(cap_source_t *out) {
    *out = feed.src;
    out->direct_dt_mean_us = feed.d_dt_n ? (uint32_t)(feed.d_dt_sum / feed.d_dt_n) : 0;
}

#ifdef CONTACT_FEED_TEST
bool contact_feed_test_ctx_read(contact_ctx_t *out) {
    return ctx_read(out);
}
#endif
