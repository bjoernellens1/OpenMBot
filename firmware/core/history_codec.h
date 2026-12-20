/* SPDX-License-Identifier: MIT */
// History v2 block encoder (docs/HISTORY.md). Pure C99, integer only, no allocation, no libc
// beyond memset/memcpy: the firmware writer (history.c) and the host tests (tests/test_history.py,
// compiled with the host gcc) include this same header.
//
// Stream model: a 50 Hz tick grid (slot * 20 ms). A frame carries the channels whose value changed
// in that tick as zigzag + LEB128 deltas against the previous value; a keyframe carries every valid
// channel absolute plus the absolute tick time. Every block starts with a keyframe and one follows
// at least every HIST_KEY_SLOTS ticks, so a block decodes on its own.
#pragma once

#include <stddef.h>
#include <stdint.h>
#include <string.h>

enum {
    HIST_MAGIC = 0x32484D4F,  // "OMH2" little endian
    HIST_VERSION = 2,
    HIST_SCHEMA = 1,
    HIST_BLOCK_BYTES = 2048,
    HIST_HEADER_BYTES = 32,
    HIST_PAYLOAD_BYTES = HIST_BLOCK_BYTES - HIST_HEADER_BYTES,
    HIST_TICK_US = 20000,
    HIST_KEY_SLOTS = 50,
    HIST_MAX_FRAME = 192,          // worst case frame or keyframe; sealing keeps this much room
    HIST_MAX_BLOCK_US = 10000000,  // a block is sealed after this long even if not full
    HIST_FLAG_FLUSHED = 1,
};

enum {
    HIST_ENC = 1 << 0,    // 2 values: left, right encoder, raw degrees (int32, wraps)
    HIST_IMU = 1 << 1,    // 6 values: gx gy gz ax ay az, raw chip counts, mean of the tick window
    HIST_SONAR = 1 << 2,  // 1 value: mm, -1 = no echo
    HIST_BATT = 1 << 3,   // 1 value: mV
    HIST_POSE = 1 << 4,   // 10 values, see HIST_POSE_FIELDS
    HIST_CMD = 1 << 5,    // 2 values: left, right wheel command in 0.1 rpm
    HIST_STATE = 1 << 6,  // 1 value: packed motion state (docs/HISTORY.md), unsigned
    HIST_EXT = 1 << 7,    // frame mask bit: an extension varint follows (keyframe bit, skipped ticks)
    HIST_POSE_FIELDS = 10,
};

typedef struct {
    int32_t enc[2];
    int32_t imu[6];
    int32_t sonar;
    int32_t batt;
    int32_t pose[HIST_POSE_FIELDS];
    int32_t cmd[2];
    uint32_t state;
} hist_values_t;

typedef struct {
    uint8_t present;  // channels carrying a fresh value in `v`; others are ignored
    hist_values_t v;
} hist_input_t;

#ifndef HIST_CRC32
// Standard CRC-32 (zlib compatible, chainable); the firmware overrides this with the ROM routine.
static inline uint32_t hist_crc32_portable(uint32_t crc, const uint8_t *data, size_t length) {
    crc = ~crc;
    while (length--) {
        crc ^= *data++;
        for (int bit = 0; bit < 8; ++bit) {
            crc = (crc >> 1) ^ (0xEDB88320u & (0u - (crc & 1u)));
        }
    }
    return ~crc;
}
#define HIST_CRC32(crc, data, length) hist_crc32_portable((crc), (data), (length))
#endif

typedef struct {
    uint8_t *block;        // HIST_BLOCK_BYTES, header first
    uint32_t len;          // payload bytes used
    uint32_t frames;
    uint32_t seq;
    uint64_t t0_us;
    uint64_t last_slot;
    uint64_t key_slot;
    uint8_t open;
    uint8_t have_key;
    uint8_t valid;         // channels that have held a value since boot
    hist_values_t cur;
} hist_enc_t;

static inline uint32_t hist_zigzag(int32_t value) {
    return ((uint32_t)value << 1) ^ (0u - ((uint32_t)value >> 31));
}

static inline int32_t hist_delta(int32_t value, int32_t base) {
    return (int32_t)((uint32_t)value - (uint32_t)base);
}

static inline uint8_t *hist_put_u32(uint8_t *out, uint32_t value) {
    while (value >= 0x80u) {
        *out++ = (uint8_t)value | 0x80u;
        value >>= 7;
    }
    *out++ = (uint8_t)value;
    return out;
}

static inline uint8_t *hist_put_u64(uint8_t *out, uint64_t value) {
    while (value >= 0x80u) {
        *out++ = (uint8_t)value | 0x80u;
        value >>= 7;
    }
    *out++ = (uint8_t)value;
    return out;
}

static inline uint8_t *hist_put_delta(uint8_t *out, int32_t value, int32_t base) {
    return hist_put_u32(out, hist_zigzag(hist_delta(value, base)));
}

static inline void hist_open(hist_enc_t *e, uint8_t *block, uint32_t seq, uint64_t t0_us) {
    e->block = block;
    e->len = 0;
    e->frames = 0;
    e->seq = seq;
    e->t0_us = t0_us;
    e->open = 1;
    e->have_key = 0;
}

static inline uint32_t hist_room(const hist_enc_t *e) {
    return HIST_PAYLOAD_BYTES - e->len;
}

static inline uint8_t *hist_put_channel(uint8_t *out, unsigned channel, const hist_values_t *v,
    const hist_values_t *base) {
    switch (channel) {
    case HIST_ENC:
        for (unsigned i = 0; i < 2; ++i) {
            out = hist_put_delta(out, v->enc[i], base->enc[i]);
        }
        break;
    case HIST_IMU:
        for (unsigned i = 0; i < 6; ++i) {
            out = hist_put_delta(out, v->imu[i], base->imu[i]);
        }
        break;
    case HIST_SONAR:
        out = hist_put_delta(out, v->sonar, base->sonar);
        break;
    case HIST_BATT:
        out = hist_put_delta(out, v->batt, base->batt);
        break;
    case HIST_POSE: {
        uint32_t mask = 0;
        for (unsigned i = 0; i < HIST_POSE_FIELDS; ++i) {
            mask |= (uint32_t)(v->pose[i] != base->pose[i]) << i;
        }
        out = hist_put_u32(out, mask);
        for (unsigned i = 0; i < HIST_POSE_FIELDS; ++i) {
            if (mask & (1u << i)) {
                out = hist_put_delta(out, v->pose[i], base->pose[i]);
            }
        }
        break;
    }
    case HIST_CMD:
        out = hist_put_delta(out, v->cmd[0], base->cmd[0]);
        out = hist_put_delta(out, v->cmd[1], base->cmd[1]);
        break;
    default:  // HIST_STATE
        out = hist_put_u32(out, v->state);
        break;
    }
    return out;
}

static inline int hist_channel_differs(unsigned channel, const hist_values_t *a, const hist_values_t *b) {
    switch (channel) {
    case HIST_ENC: return a->enc[0] != b->enc[0] || a->enc[1] != b->enc[1];
    case HIST_IMU: return memcmp(a->imu, b->imu, sizeof(a->imu)) != 0;
    case HIST_SONAR: return a->sonar != b->sonar;
    case HIST_BATT: return a->batt != b->batt;
    case HIST_POSE: return memcmp(a->pose, b->pose, sizeof(a->pose)) != 0;
    case HIST_CMD: return a->cmd[0] != b->cmd[0] || a->cmd[1] != b->cmd[1];
    default: return a->state != b->state;
    }
}

static inline void hist_copy_channel(unsigned channel, hist_values_t *to, const hist_values_t *from) {
    switch (channel) {
    case HIST_ENC: memcpy(to->enc, from->enc, sizeof(to->enc)); break;
    case HIST_IMU: memcpy(to->imu, from->imu, sizeof(to->imu)); break;
    case HIST_SONAR: to->sonar = from->sonar; break;
    case HIST_BATT: to->batt = from->batt; break;
    case HIST_POSE: memcpy(to->pose, from->pose, sizeof(to->pose)); break;
    case HIST_CMD: memcpy(to->cmd, from->cmd, sizeof(to->cmd)); break;
    default: to->state = from->state; break;
    }
}

// Encodes one tick. Returns the bytes appended (0 when nothing changed and no keyframe is due),
// or -1 when less than HIST_MAX_FRAME bytes are left (nothing is written then).
static inline int hist_frame(hist_enc_t *e, uint64_t slot, uint64_t tick_us, const hist_input_t *in) {
    if (!e->open || hist_room(e) < HIST_MAX_FRAME) {
        return -1;
    }
    static const hist_values_t zero = {.state = 0};
    uint8_t *const start = e->block + HIST_HEADER_BYTES + e->len;
    uint8_t *out = start;
    if (!e->have_key || slot - e->key_slot >= HIST_KEY_SLOTS) {
        for (unsigned bit = 0; bit < 7; ++bit) {
            const unsigned channel = 1u << bit;
            if (in->present & channel) {
                hist_copy_channel(channel, &e->cur, &in->v);
                e->valid |= channel;
            }
        }
        *out++ = HIST_EXT;
        out = hist_put_u32(out, 1);
        out = hist_put_u64(out, slot);
        for (unsigned i = 0; i < 8; ++i) {
            *out++ = (uint8_t)(tick_us >> (8 * i));
        }
        *out++ = e->valid;
        for (unsigned bit = 0; bit < 7; ++bit) {
            const unsigned channel = 1u << bit;
            if (e->valid & channel) {
                out = hist_put_channel(out, channel, &e->cur, &zero);  // absolute = delta from 0
            }
        }
        e->have_key = 1;
        e->key_slot = slot;
    } else {
        const uint64_t skip = e->last_slot < slot ? slot - e->last_slot - 1 : 0;
        uint8_t *const mask_at = out++;
        uint8_t mask = 0;
        if (skip) {
            out = hist_put_u32(out, (uint32_t)(skip < 0x7FFFFFFFu ? skip : 0x7FFFFFFFu) << 1);
            mask = HIST_EXT;
        }
        for (unsigned bit = 0; bit < 7; ++bit) {
            const unsigned channel = 1u << bit;
            if ((in->present & channel)
                && (!(e->valid & channel) || hist_channel_differs(channel, &in->v, &e->cur))) {
                out = hist_put_channel(out, channel, &in->v, &e->cur);
                hist_copy_channel(channel, &e->cur, &in->v);
                e->valid |= channel;
                mask |= channel;
            }
        }
        if ((mask & 0x7F) == 0) {
            return 0;  // nothing changed: the frame is not stored
        }
        *mask_at = mask;
    }
    e->last_slot = slot;
    e->len += (uint32_t)(out - start);
    ++e->frames;
    return (int)(out - start);
}

// Writes the 32-byte header (and zeroes the unused tail) of the open block and closes it.
static inline void hist_seal(hist_enc_t *e, uint32_t dropped, uint16_t flags) {
    uint8_t *h = e->block;
    const uint16_t frames = e->frames > 0xFFFFu ? 0xFFFFu : (uint16_t)e->frames;
    h[0] = 'O'; h[1] = 'M'; h[2] = 'H'; h[3] = '2';
    h[4] = HIST_VERSION;
    h[5] = HIST_SCHEMA;
    h[6] = (uint8_t)flags; h[7] = (uint8_t)(flags >> 8);
    for (unsigned i = 0; i < 4; ++i) {
        h[8 + i] = (uint8_t)(e->seq >> (8 * i));
        h[24 + i] = (uint8_t)(dropped >> (8 * i));
    }
    for (unsigned i = 0; i < 8; ++i) {
        h[12 + i] = (uint8_t)(e->t0_us >> (8 * i));
    }
    h[20] = (uint8_t)frames; h[21] = (uint8_t)(frames >> 8);
    h[22] = (uint8_t)e->len; h[23] = (uint8_t)(e->len >> 8);
    memset(e->block + HIST_HEADER_BYTES + e->len, 0, HIST_PAYLOAD_BYTES - e->len);
    uint32_t crc = HIST_CRC32(0, h, 28);
    crc = HIST_CRC32(crc, h + HIST_HEADER_BYTES, e->len);
    for (unsigned i = 0; i < 4; ++i) {
        h[28 + i] = (uint8_t)(crc >> (8 * i));
    }
    e->open = 0;
}

// Block lifecycle shared by the firmware and the host tests: opens, fills, seals (full, 10 s old,
// or flush requested) and hands every sealed block to `emit`.
typedef struct {
    hist_enc_t e;
    uint8_t work[HIST_BLOCK_BYTES];
    uint32_t next_seq;
    uint32_t dropped;      // ticks the writer never saw (late wake-ups), cumulative
    uint64_t last_slot;
    uint8_t have_slot;
    volatile uint8_t flush;
    void (*emit)(void *context, const uint8_t *block, uint32_t seq);
    void *context;
} hist_writer_t;

static inline void hist_writer_init(hist_writer_t *w, void (*emit)(void *, const uint8_t *, uint32_t), void *context) {
    memset(w, 0, sizeof(*w));
    w->emit = emit;
    w->context = context;
}

static inline void hist_writer_seal(hist_writer_t *w, uint16_t flags) {
    if (w->e.open && w->e.frames) {
        hist_seal(&w->e, w->dropped, flags);
        w->emit(w->context, w->work, w->e.seq);
        w->next_seq = w->e.seq + 1;
    }
    w->e.open = 0;
}

static inline void hist_writer_push(hist_writer_t *w, uint64_t slot, uint64_t tick_us, const hist_input_t *in) {
    if (w->have_slot && slot > w->last_slot + 1) {
        w->dropped += (uint32_t)(slot - w->last_slot - 1);
    }
    w->last_slot = slot;
    w->have_slot = 1;
    if (w->e.open) {
        if (w->flush) {
            w->flush = 0;
            hist_writer_seal(w, HIST_FLAG_FLUSHED);
        } else if (hist_room(&w->e) < HIST_MAX_FRAME || tick_us - w->e.t0_us >= HIST_MAX_BLOCK_US) {
            hist_writer_seal(w, 0);
        }
    }
    if (!w->e.open) {
        hist_open(&w->e, w->work, w->next_seq, tick_us);
        w->flush = 0;
    }
    hist_frame(&w->e, slot, tick_us, in);
}
