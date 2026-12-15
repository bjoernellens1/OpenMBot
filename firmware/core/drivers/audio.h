/* SPDX-License-Identifier: MIT */
// Speaker and microphone on the CyberPi I2S pins (docs/AUDIO.md). A playback/capture task on CPU1
// owns the I2S channels; the engine (audio_synth.c) mixes the PCM ring and the tone synthesizer.
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "py/obj.h"

// Streaming producer (authenticated speech stream, audio_stream.c): s16le PCM at 16 kHz mono.
// Returns the number of bytes accepted (whole samples); never blocks.
size_t openmbot_audio_feed(const uint8_t *pcm, size_t bytes);
size_t openmbot_audio_space_bytes(void);
void openmbot_audio_feed_end(void);
// Drop queued sound without waiting (any task).
void openmbot_audio_clear_async(void);
// True once queued PCM and tones have all been played out.
bool openmbot_audio_idle(void);
// Optional board hook (weak): switch the amplifier enable (an expander pin once identified).
void openmbot_audio_amp(bool on);

// Peripheral power (docs/POWER.md): `blocked` releases the I2S channels and keeps them down (tones and
// capture then run without hardware); the release alone lets the next request bring them back.
void openmbot_audio_power(bool speaker, bool blocked);  // speaker = true: I2S TX, false: the microphone
void openmbot_audio_release(void);
void openmbot_audio_hw_state(bool *tx, bool *rx, bool *tx_blocked, bool *rx_blocked);

// native_core entries (registered in native_core.c).
extern const mp_obj_fun_builtin_var_t openmbot_audio_pins_obj;
extern const mp_obj_fun_builtin_var_t openmbot_audio_tone_obj;
extern const mp_obj_fun_builtin_var_t openmbot_audio_play_obj;
extern const mp_obj_fun_builtin_fixed_t openmbot_audio_stop_obj;
extern const mp_obj_fun_builtin_var_t openmbot_audio_volume_obj;
extern const mp_obj_fun_builtin_fixed_t openmbot_audio_status_obj;
extern const mp_obj_fun_builtin_var_t openmbot_audio_probe_tone_obj;
extern const mp_obj_fun_builtin_fixed_t openmbot_mic_level_obj;
extern const mp_obj_fun_builtin_var_t openmbot_mic_read_obj;
extern const mp_obj_fun_builtin_var_t openmbot_mic_probe_obj;
