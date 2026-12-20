/* SPDX-License-Identifier: MIT */
// Host harness for firmware/core/drivers/audio_synth.c (compiled into a shared library by tests/test_audio.py).
#include <stdint.h>
#include <string.h>

#include "audio_synth.h"

static int16_t ring_storage[1024];
static audio_engine_t engine;

void ah_reset(int volume) {
    audio_synth_init();
    audio_engine_init(&engine, ring_storage, 1024);
    audio_engine_set_volume(&engine, (uint32_t)volume);
}

int ah_push_note(int hz0, int hz1, int ms, int wave, int amp, int attack, int decay, int sustain, int release) {
    audio_note_t note = {.hz0 = hz0, .hz1 = hz1, .ms = ms, .wave = wave, .amp = amp, .attack_ms = attack,
        .decay_ms = decay, .sustain = sustain, .release_ms = release};
    return audio_notes_push(&engine.notes, &note);
}

// Mixes `blocks` blocks of AUDIO_BLOCK samples into out (blocks * AUDIO_BLOCK entries).
void ah_mix(int blocks, int16_t *out) {
    for (int b = 0; b < blocks; ++b) {
        audio_mix(&engine, out + b * AUDIO_BLOCK, AUDIO_BLOCK);
    }
}

int ah_write_pcm(const int16_t *pcm, int n, int end) {
    atomic_store(&engine.ring.ended, 0);
    int wrote = (int)audio_ring_write(&engine.ring, pcm, (uint32_t)n);
    if (end) {
        atomic_store(&engine.ring.ended, 1);
    }
    return wrote;
}

uint32_t ah_underruns(void) { return atomic_load(&engine.underruns); }
int ah_busy(void) { return audio_engine_busy(&engine); }
int ah_volume(void) { return (int)audio_engine_volume(&engine); }
int ah_block(void) { return AUDIO_BLOCK; }

uint32_t ah_level(const int16_t *samples, int n) {
    audio_level_t level;
    audio_level_init(&level);
    for (int i = 0; i + AUDIO_BLOCK <= n; i += AUDIO_BLOCK) {
        audio_level_push(&level, samples + i, AUDIO_BLOCK);
    }
    return audio_level_rms(&level);
}
