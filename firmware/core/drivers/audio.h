/* SPDX-License-Identifier: MIT */
// Speaker and microphone on the CyberPi I2S pins (docs/AUDIO.md). A playback/capture task on CPU1
// owns the I2S channels; the engine (audio_synth.c) mixes the PCM ring and the tone synthesizer.
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "py/obj.h"
#include "audio_synth.h"

// Streaming producer (authenticated speech stream, audio_stream.c): s16le PCM at 16 kHz mono.
// Returns the number of bytes accepted (whole samples); never blocks.
size_t openmbot_audio_feed(const uint8_t *pcm, size_t bytes);
size_t openmbot_audio_space_bytes(void);
void openmbot_audio_feed_end(void);
// Drop queued sound without waiting (any task).
void openmbot_audio_clear_async(void);
// True once queued PCM and tones have all been played out.
bool openmbot_audio_idle(void);

// Remote speaker-pin test and saved pin (MAV_CMD_USER_4, hw_command.h). Starts a short task and returns at once:
// 0 started, 1 busy (armed, driving or a test is running), 2 audio unavailable, 3 bad arguments. pin must be 5, 25, 26
// or 27; ms == 0 only stores/keeps the pin (keep required); pin -1 with keep and ms == 0 clears the saved pin.
// keep applies the pin and stores it in NVS; otherwise the previous pin is restored after the tone.
int openmbot_audio_test_request(int pin, int hz, int ms, bool keep);
int openmbot_audio_dout(void);          // active speaker data pin (-1 unset); applies the saved pin first
int openmbot_audio_last_error(void);    // I2S error of the last hardware bring-up
int openmbot_audio_test_result(void);   // -1 while a test runs, else the I2S error of the last test (0 ok)
// Extend the opt-in parking alert for up to 2 s. Zero disables it. Starts audio asynchronously.
bool openmbot_audio_park_lease(uint32_t hold_ms);
// Queue a quiet feedback tone from the board I/O task without waiting for space.
void openmbot_audio_cue(uint16_t from_hz, uint16_t to_hz, uint16_t ms, uint8_t amp);

// Peripheral power (docs/POWER.md): `blocked` releases the I2S channels and keeps them down (tones and
// capture then run without hardware); the release alone lets the next request bring them back.
void openmbot_audio_power(bool speaker, bool blocked);  // speaker = true: I2S TX, false: the microphone
void openmbot_audio_release(void);
void openmbot_audio_hw_state(bool *tx, bool *rx, bool *tx_blocked, bool *rx_blocked);
// Low-latency 10 ms streaming microphone features (spinlock snapshot; returns false if mic inactive).
bool openmbot_audio_mic_features(audio_mic_features_t *out);
// Extend microphone I2S RX keepalive (ms, capped at AUDIO_IDLE_US) from native tasks without Python wakeups.
bool openmbot_audio_mic_keepalive(uint32_t hold_ms);

// native_core entries (registered in native_core.c).
extern const mp_obj_fun_builtin_var_t openmbot_audio_pins_obj;
extern const mp_obj_fun_builtin_var_t openmbot_audio_tone_obj;
extern const mp_obj_fun_builtin_var_t openmbot_audio_play_obj;
extern const mp_obj_fun_builtin_fixed_t openmbot_audio_stop_obj;
extern const mp_obj_fun_builtin_var_t openmbot_audio_volume_obj;
extern const mp_obj_fun_builtin_fixed_t openmbot_audio_status_obj;
extern const mp_obj_fun_builtin_var_t openmbot_audio_probe_tone_obj;
extern const mp_obj_fun_builtin_fixed_t openmbot_mic_level_obj;
extern const mp_obj_fun_builtin_fixed_t openmbot_mic_features_obj;
extern const mp_obj_fun_builtin_var_t openmbot_mic_read_obj;
extern const mp_obj_fun_builtin_var_t openmbot_mic_probe_obj;
