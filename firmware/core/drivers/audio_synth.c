/* SPDX-License-Identifier: MIT */

#include <math.h>
#include <string.h>

#include "audio_synth.h"

enum {
    SINE_BITS = 8,
    SINE_SIZE = 1 << SINE_BITS,
    PEAK = 20000,  // amp = 100 reaches about -4 dBFS
};

static int16_t sine_table[SINE_SIZE + 1];
static bool table_ready;

void audio_synth_init(void) {
    if (table_ready) {
        return;
    }
    for (int i = 0; i <= SINE_SIZE; ++i) {
        sine_table[i] = (int16_t)lrint(32767.0 * sin(6.283185307179586 * i / SINE_SIZE));
    }
    table_ready = true;
}

/* ---- ring ---- */

void audio_ring_init(audio_ring_t *r, int16_t *buf, uint32_t capacity) {
    r->buf = buf;
    r->mask = capacity - 1;
    atomic_store(&r->head, 0);
    atomic_store(&r->tail, 0);
    atomic_store(&r->ended, true);
}

uint32_t audio_ring_count(const audio_ring_t *r) {
    return atomic_load_explicit(&r->head, memory_order_acquire) - atomic_load_explicit(&r->tail, memory_order_acquire);
}

uint32_t audio_ring_space(const audio_ring_t *r) {
    return r->mask + 1 - audio_ring_count(r);
}

uint32_t audio_ring_write(audio_ring_t *r, const int16_t *src, uint32_t n) {
    uint32_t head = atomic_load_explicit(&r->head, memory_order_relaxed);
    uint32_t space = r->mask + 1 - (head - atomic_load_explicit(&r->tail, memory_order_acquire));
    if (n > space) {
        n = space;
    }
    for (uint32_t i = 0; i < n; ++i) {
        r->buf[(head + i) & r->mask] = src[i];
    }
    atomic_store_explicit(&r->head, head + n, memory_order_release);
    return n;
}

uint32_t audio_ring_read(audio_ring_t *r, int16_t *dst, uint32_t n) {
    uint32_t tail = atomic_load_explicit(&r->tail, memory_order_relaxed);
    uint32_t have = atomic_load_explicit(&r->head, memory_order_acquire) - tail;
    if (n > have) {
        n = have;
    }
    for (uint32_t i = 0; i < n; ++i) {
        dst[i] = r->buf[(tail + i) & r->mask];
    }
    atomic_store_explicit(&r->tail, tail + n, memory_order_release);
    return n;
}

void audio_ring_discard(audio_ring_t *r) {
    atomic_store_explicit(&r->tail, atomic_load_explicit(&r->head, memory_order_acquire), memory_order_release);
}

/* ---- engine ---- */

void audio_engine_init(audio_engine_t *e, int16_t *ring_buf, uint32_t ring_capacity) {
    memset(&e->notes, 0, sizeof(e->notes));
    memset(&e->voice, 0, sizeof(e->voice));
    audio_ring_init(&e->ring, ring_buf, ring_capacity);
    atomic_store(&e->underruns, 0);
    atomic_store(&e->clear_req, false);
    audio_engine_set_volume(e, 60);
}

void audio_engine_set_volume(audio_engine_t *e, uint32_t percent) {
    if (percent > 100) {
        percent = 100;
    }
    // Quadratic curve: 50 % sounds about half as loud, not 6 dB down only.
    atomic_store(&e->gain_q15, (percent * percent * 32768u) / 10000u);
}

uint32_t audio_engine_volume(const audio_engine_t *e) {
    uint32_t gain = atomic_load(&e->gain_q15);
    return audio_isqrt64((uint64_t)gain * 10000u / 32768u);
}

bool audio_notes_push(audio_notes_t *q, const audio_note_t *note) {
    uint32_t head = atomic_load_explicit(&q->head, memory_order_relaxed);
    if (head - atomic_load_explicit(&q->tail, memory_order_acquire) >= AUDIO_NOTE_QUEUE) {
        return false;
    }
    q->notes[head & (AUDIO_NOTE_QUEUE - 1)] = *note;
    atomic_store_explicit(&q->head, head + 1, memory_order_release);
    return true;
}

uint32_t audio_notes_pending(const audio_notes_t *q) {
    return atomic_load_explicit(&q->head, memory_order_acquire) - atomic_load_explicit(&q->tail, memory_order_acquire);
}

bool audio_engine_busy(const audio_engine_t *e) {
    return e->voice.active || audio_notes_pending(&e->notes) != 0 || audio_ring_count(&e->ring) != 0
        || atomic_load(&e->clear_req);
}

void audio_engine_clear(audio_engine_t *e) {
    atomic_store(&e->notes.tail, atomic_load(&e->notes.head));
    e->voice.active = false;
    audio_ring_discard(&e->ring);
    atomic_store(&e->clear_req, false);
}

/* ---- synthesizer ---- */

static uint32_t ms_to_samples(uint32_t ms) {
    return ms * (AUDIO_RATE / 1000u);
}

static int32_t hz_to_inc(uint32_t hz) {
    // phase is 32 bit: one cycle = 2^32 counts.
    return (int32_t)(((uint64_t)hz << 32) / AUDIO_RATE);
}

void audio_voice_start(audio_voice_t *v, const audio_note_t *note) {
    memset(v, 0, sizeof(*v));
    v->note = *note;
    v->total = ms_to_samples(note->ms);
    if (v->total == 0 || note->wave >= AUDIO_WAVE_COUNT) {
        return;
    }
    uint32_t attack = note->attack_ms ? ms_to_samples(note->attack_ms) : ms_to_samples(note->ms < 20 ? note->ms / 4 : 5);
    uint32_t release = note->release_ms ? ms_to_samples(note->release_ms) : ms_to_samples(note->ms < 90 ? note->ms / 3 : 30);
    uint32_t decay = ms_to_samples(note->decay_ms);
    if (attack > v->total / 2) {
        attack = v->total / 2;
    }
    if (release > v->total - attack) {
        release = v->total - attack;
    }
    if (decay > v->total - attack - release) {
        decay = v->total - attack - release;
    }
    v->attack = attack;
    v->release = release;
    v->decay = decay;
    uint32_t sustain = (note->decay_ms == 0 && note->sustain == 0) ? 100 : note->sustain;
    if (sustain > 100) {
        sustain = 100;
    }
    v->sustain_q15 = (int32_t)(sustain * 32767u / 100u);
    v->attack_step = attack ? ((32767u << 16) / attack) : 0u;
    v->decay_step = decay ? (((uint32_t)(32767 - v->sustain_q15) << 16) / decay) : 0u;
    v->release_step = release ? ((32768u << 16) / release) : 0u;
    uint32_t amp = note->amp > 100 ? 100 : note->amp;
    v->amp_q15 = (int32_t)(amp * 32767u / 100u);
    v->inc = hz_to_inc(note->hz0);
    int32_t end = note->hz1 ? hz_to_inc(note->hz1) : v->inc;
    v->dinc = (int32_t)(((int64_t)end - v->inc) / (int64_t)v->total);
    v->active = true;
}

static inline int32_t wave_at(uint32_t phase, uint8_t wave) {
    switch (wave) {
        case AUDIO_WAVE_SQUARE:
            return (phase & 0x80000000u) ? -32767 : 32767;
        case AUDIO_WAVE_TRIANGLE: {
            int32_t p = (int32_t)(phase >> 16);  // 0..65535
            p = (p & 0x8000) ? (0xFFFF - p) : p;  // fold to 0..32767
            return (p - 16384) * 2;
        }
        default: {
            uint32_t index = phase >> (32 - SINE_BITS);
            int32_t frac = (int32_t)((phase >> (32 - SINE_BITS - 8)) & 0xFF);
            int32_t a = sine_table[index];
            return a + (((int32_t)sine_table[index + 1] - a) * frac >> 8);
        }
    }
}

static inline int32_t envelope(const audio_voice_t *v) {
    uint32_t pos = v->pos;
    int32_t e;
    if (pos < v->attack) {
        e = (int32_t)(((uint64_t)pos * v->attack_step) >> 16);
    } else if (pos < v->attack + v->decay) {
        e = 32767 - (int32_t)(((uint64_t)(pos - v->attack) * v->decay_step) >> 16);
    } else {
        e = v->sustain_q15;
    }
    uint32_t left = v->total - pos;
    if (left < v->release) {
        int32_t rel = (int32_t)(((uint64_t)left * v->release_step) >> 16);
        e = (int32_t)(((int64_t)e * rel) >> 15);
    }
    return e;
}

uint32_t audio_voice_render(audio_voice_t *v, int32_t *acc, uint32_t n) {
    if (!v->active) {
        return 0;
    }
    uint32_t left = v->total - v->pos;
    if (n > left) {
        n = left;
    }
    if (v->note.hz0 == 0) {  // rest
        v->pos += n;
    } else {
        for (uint32_t i = 0; i < n; ++i) {
            int32_t s = wave_at(v->phase, v->note.wave);
            s = (int32_t)(((int64_t)s * envelope(v)) >> 15);
            s = (int32_t)(((int64_t)s * v->amp_q15) >> 15);
            acc[i] += (int32_t)(((int64_t)s * PEAK) >> 15);
            v->phase += (uint32_t)v->inc;
            v->inc += v->dinc;
            ++v->pos;
        }
    }
    if (v->pos >= v->total) {
        v->active = false;
    }
    return n;
}

static bool next_note(audio_engine_t *e) {
    uint32_t tail = atomic_load_explicit(&e->notes.tail, memory_order_relaxed);
    if (atomic_load_explicit(&e->notes.head, memory_order_acquire) == tail) {
        return false;
    }
    audio_voice_start(&e->voice, &e->notes.notes[tail & (AUDIO_NOTE_QUEUE - 1)]);
    atomic_store_explicit(&e->notes.tail, tail + 1, memory_order_release);
    return true;
}

bool audio_mix(audio_engine_t *e, int16_t *out, uint32_t n) {
    int32_t acc[AUDIO_BLOCK];
    int16_t pcm[AUDIO_BLOCK];
    if (n > AUDIO_BLOCK) {
        n = AUDIO_BLOCK;
    }
    if (atomic_exchange(&e->clear_req, false)) {
        audio_engine_clear(e);
    }
    memset(acc, 0, n * sizeof(acc[0]));
    bool audible = false;
    uint32_t done = 0;
    while (done < n) {
        if (!e->voice.active && !next_note(e)) {
            break;
        }
        uint32_t got = audio_voice_render(&e->voice, acc + done, n - done);
        done += got;
        audible = true;
    }
    uint32_t have = audio_ring_read(&e->ring, pcm, n);
    for (uint32_t i = 0; i < have; ++i) {
        acc[i] += pcm[i];
    }
    if (have < n && !atomic_load(&e->ring.ended)) {
        atomic_fetch_add(&e->underruns, 1);  // the producer fell behind: the rest of the block is silence
        atomic_store(&e->ring.ended, true);  // one count per dry spell
    }
    audible = audible || have != 0;
    int32_t gain = (int32_t)atomic_load(&e->gain_q15);
    for (uint32_t i = 0; i < n; ++i) {
        int32_t s = (int32_t)(((int64_t)acc[i] * gain) >> 15);
        out[i] = (int16_t)(s > 32767 ? 32767 : (s < -32768 ? -32768 : s));
    }
    return audible;
}

/* ---- microphone level ---- */

uint32_t audio_park_period_ms(int32_t range_mm, bool already_near) {
    if (range_mm <= 0 || range_mm > (already_near ? 440 : 400)) {
        return 0;
    }
    if (range_mm <= 80) {
        return 150;
    }
    if (range_mm >= 400) {
        return 850;
    }
    return 150 + 700 * (range_mm - 80) / 320;
}

void audio_level_init(audio_level_t *l) {
    memset(l, 0, sizeof(*l));
}

void audio_level_push(audio_level_t *l, const int16_t *samples, uint32_t n) {
    // One call per 10 ms block (160 frames): fills one slot of the 100 ms window.
    // 32-bit multiply avoids software 64x64 multiply (__muldi3) on 32-bit Xtensa LX6.
    int32_t sum = 0;
    uint64_t sumsq = 0;
    for (uint32_t i = 0; i < n; ++i) {
        int32_t v = samples[i];
        sum += v;
        sumsq += (uint32_t)(v * v);
    }
    l->sum[l->slot] = sum;
    l->sumsq[l->slot] = sumsq;
    l->count[l->slot] = n;
    l->slot = (l->slot + 1) % AUDIO_LEVEL_SLOTS;
}

uint32_t audio_isqrt64(uint64_t v) {
    uint64_t r = 0;
    uint64_t bit = 1ull << 62;
    while (bit > v) {
        bit >>= 2;
    }
    while (bit) {
        if (v >= r + bit) {
            v -= r + bit;
            r = (r >> 1) + bit;
        } else {
            r >>= 1;
        }
        bit >>= 2;
    }
    return (uint32_t)r;
}

uint32_t audio_level_rms(const audio_level_t *l) {
    int64_t sum = 0;
    uint64_t sumsq = 0;
    uint64_t count = 0;
    for (int i = 0; i < AUDIO_LEVEL_SLOTS; ++i) {
        sum += l->sum[i];
        sumsq += l->sumsq[i];
        count += l->count[i];
    }
    if (count == 0) {
        return 0;
    }
    uint64_t mean_sq = sumsq / count;
    int64_t mean = sum / (int64_t)count;
    uint64_t dc = (uint64_t)(mean * mean);
    return audio_isqrt64(mean_sq > dc ? mean_sq - dc : 0);
}

static inline uint32_t iabs32(int32_t v) {
    return (uint32_t)(v < 0 ? -v : v);
}

static inline uint16_t sat_u16(uint32_t v) {
    return (uint16_t)(v > 32767u ? 32767u : v);
}

void audio_mic_feat_init(audio_mic_feat_state_t *s) {
    memset(s, 0, sizeof(*s));
}

void audio_mic_feat_push(audio_mic_feat_state_t *s, const int16_t *samples, uint32_t n, int64_t stamp_us) {
    if (n == 0u) {
        return;
    }
    int32_t sum = 0;
    uint64_t sumsq = 0;
    uint32_t hf_acc = 0;
    uint32_t b0 = 0, b1 = 0, b2 = 0, b3 = 0;
    int32_t dc = s->dc;       // Q7 fixed-point DC estimate (zero deadband)
    int32_t lp1 = s->lp1;     // Q4 fixed-point lowpass (~160 Hz)
    int32_t lp2 = s->lp2;     // Q2 fixed-point lowpass (~650 Hz)
    int32_t lp3 = s->lp3;     // Q1 fixed-point lowpass (~1.8 kHz)
    int32_t prev = s->prev;
    uint32_t peak = 0;
    for (uint32_t i = 0; i < n; ++i) {
        int32_t v = samples[i];
        sum += v;
        sumsq += (uint32_t)(v * v);
        // Zero-deadband Q-scaled DC blocker + shift-only 1-pole cascade (zero multiplies/divisions).
        dc += v - (dc >> 7);
        int32_t x = v - (dc >> 7);
        uint32_t ax = iabs32(x);
        if (ax > peak) {
            peak = ax;
        }
        hf_acc += iabs32(x - prev);
        prev = x;
        lp1 += x - (lp1 >> 4);
        lp2 += x - (lp2 >> 2);
        lp3 += x - (lp3 >> 1);
        int32_t y1 = lp1 >> 4;
        int32_t y2 = lp2 >> 2;
        int32_t y3 = lp3 >> 1;
        b0 += iabs32(y1);
        b1 += iabs32(y2 - y1);
        b2 += iabs32(y3 - y2);
        b3 += iabs32(x - y3);
    }
    s->dc = dc;
    s->lp1 = lp1;
    s->lp2 = lp2;
    s->lp3 = lp3;
    s->prev = prev;
    uint64_t mean_sq = sumsq / n;
    int64_t mean = sum / (int64_t)n;
    uint64_t dc_sq = (uint64_t)(mean * mean);
    s->latest.rms = sat_u16(audio_isqrt64(mean_sq > dc_sq ? mean_sq - dc_sq : 0));
    s->latest.peak = sat_u16(peak);
    s->latest.hf = sat_u16(hf_acc / n);
    s->latest.band[0] = sat_u16(b0 / n);
    s->latest.band[1] = sat_u16(b1 / n);
    s->latest.band[2] = sat_u16(b2 / n);
    s->latest.band[3] = sat_u16(b3 / n);
    ++s->latest.seq;
    s->latest.stamp_us = stamp_us;
}
