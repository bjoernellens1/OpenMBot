/* SPDX-License-Identifier: MIT */
#pragma once

#include <stdatomic.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* Pure-C audio engine core (no ESP-IDF, no MicroPython): PCM ring, tone/chirp synthesizer, mixer
 * and microphone level meter. drivers/audio.c wraps it with the I2S driver and tasks; the same file
 * builds on the host for tests/test_audio_synth.py. Integer only in the render and mix paths. */

#define AUDIO_RATE 16000
#define AUDIO_BLOCK 160          // frames per DMA block and per level slot (10 ms)
#define AUDIO_NOTE_QUEUE 32      // queued notes (power of two)
#define AUDIO_LEVEL_SLOTS 10     // 10 x 10 ms = the 100 ms meter window

typedef enum { AUDIO_WAVE_SINE, AUDIO_WAVE_SQUARE, AUDIO_WAVE_TRIANGLE, AUDIO_WAVE_COUNT } audio_wave_t;

/* Single-consumer ring of int16 samples. Capacity is a power of two. The consumer owns `tail`,
 * the producer owns `head`; several producers must be serialised by the caller. */
typedef struct {
    int16_t *buf;
    uint32_t mask;
    _Atomic uint32_t head;
    _Atomic uint32_t tail;
    _Atomic bool ended;  // producer finished the stream: running dry is not an underrun
} audio_ring_t;

void audio_ring_init(audio_ring_t *r, int16_t *buf, uint32_t capacity);
uint32_t audio_ring_count(const audio_ring_t *r);
uint32_t audio_ring_space(const audio_ring_t *r);
uint32_t audio_ring_write(audio_ring_t *r, const int16_t *src, uint32_t n);
uint32_t audio_ring_read(audio_ring_t *r, int16_t *dst, uint32_t n);
void audio_ring_discard(audio_ring_t *r);  // consumer side: drop everything queued

/* One note: a tone or a sweep from hz0 to hz1 with an ADSR envelope. hz0 == 0 is a rest. */
typedef struct {
    uint16_t hz0;
    uint16_t hz1;          // 0 = constant at hz0
    uint16_t ms;
    uint8_t wave;          // audio_wave_t
    uint8_t amp;           // 0..100
    uint16_t attack_ms;    // 0 = default min(5, ms/4)
    uint16_t decay_ms;     // 0 = none
    uint8_t sustain;       // 0..100 after the decay; 0 with decay_ms == 0 means 100
    uint16_t release_ms;   // 0 = default min(30, ms/3)
} audio_note_t;

typedef struct {
    audio_note_t note;
    uint32_t pos;
    uint32_t total;
    uint32_t attack, decay, release;
    uint32_t attack_step, decay_step, release_step;  // Q16 per-sample envelope slopes (avoids 64-bit div per sample)
    int32_t sustain_q15;
    uint32_t phase;
    int32_t inc;
    int32_t dinc;
    int32_t amp_q15;
    bool active;
} audio_voice_t;

typedef struct {
    audio_note_t notes[AUDIO_NOTE_QUEUE];
    _Atomic uint32_t head;
    _Atomic uint32_t tail;
} audio_notes_t;

typedef struct {
    audio_ring_t ring;
    audio_notes_t notes;
    audio_voice_t voice;
    _Atomic uint32_t gain_q15;     // software volume
    _Atomic uint32_t underruns;
    _Atomic bool clear_req;        // a producer asked the player to drop queued sound
} audio_engine_t;

typedef struct {
    int32_t sum[AUDIO_LEVEL_SLOTS];
    uint64_t sumsq[AUDIO_LEVEL_SLOTS];
    uint32_t count[AUDIO_LEVEL_SLOTS];
    uint32_t slot;
} audio_level_t;

/* Low-latency 10 ms streaming acoustic features (pure integer, zero float, zero allocation).
 * Computed once per 160-sample DMA block for impact/virtual-bumper & diagnostics. */
typedef struct {
    uint16_t rms;       // 10 ms block AC RMS (0..32767)
    uint16_t peak;      // 10 ms block peak |sample - mean| (0..32767)
    uint16_t hf;        // mean |s[i] - s[i-1]| high-frequency transient energy
    uint16_t band[4];   // 4 shift-only IIR sub-band mean-abs energies (low -> high)
    uint32_t seq;       // monotonically increasing block sequence
    int64_t stamp_us;   // block receipt timestamp (esp_timer us)
} audio_mic_features_t;

typedef struct {
    int32_t dc;
    int32_t lp1, lp2, lp3;
    int32_t prev;
    audio_mic_features_t latest;
} audio_mic_feat_state_t;

void audio_synth_init(void);  // builds the sine table once (uses libm)
// Parking cadence from a fresh sonar distance in mm. Zero means silent.
uint32_t audio_park_period_ms(int32_t range_mm, bool already_near);
void audio_engine_init(audio_engine_t *e, int16_t *ring_buf, uint32_t ring_capacity);
void audio_engine_set_volume(audio_engine_t *e, uint32_t percent);
uint32_t audio_engine_volume(const audio_engine_t *e);
bool audio_notes_push(audio_notes_t *q, const audio_note_t *note);  // false when the queue is full
uint32_t audio_notes_pending(const audio_notes_t *q);
// True while anything is queued, sounding or buffered (consumer side).
bool audio_engine_busy(const audio_engine_t *e);
// Drop notes, the sounding voice and buffered PCM (call from the playback task).
void audio_engine_clear(audio_engine_t *e);

void audio_voice_start(audio_voice_t *v, const audio_note_t *note);
// Adds up to n samples of the voice into acc (32-bit accumulator); returns the number rendered.
uint32_t audio_voice_render(audio_voice_t *v, int32_t *acc, uint32_t n);

/* Fills out[0..n) with the next n mono samples: queued notes plus ring PCM, gain and clipping.
 * Missing PCM is silence (an underrun when the producer has not ended the stream).
 * Returns true if anything audible was mixed. Playback-task side only. */
bool audio_mix(audio_engine_t *e, int16_t *out, uint32_t n);

void audio_level_init(audio_level_t *l);
void audio_level_push(audio_level_t *l, const int16_t *samples, uint32_t n);
uint32_t audio_level_rms(const audio_level_t *l);  // RMS about the mean over the window
uint32_t audio_isqrt64(uint64_t v);
void audio_mic_feat_init(audio_mic_feat_state_t *s);
void audio_mic_feat_push(audio_mic_feat_state_t *s, const int16_t *samples, uint32_t n, int64_t stamp_us);
