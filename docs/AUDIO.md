# Audio: speaker, microphone, emoji sounds and speech

Native Core supplies the speaker and microphone drivers. Install `firmware/core/audio.py` as `/audio.py`
for the on-device Python API. Host speech uses the existing authenticated PCM stream.

## CyberPi wiring

| Function | Connection |
|---|---|
| Speaker | ESP32 internal DAC channel 0, GPIO25 |
| Amplifier enable | AW9523B at `0x58`, P1_3, active high |
| Microphone | ES8218E at `0x10`, I2S1 input on GPIO35, BCLK GPIO13, WS GPIO14, MCLK GPIO0 |

The speaker uses the DAC DMA controller on I2S0. The microphone uses the right slot of 16-bit Philips I2S
at 16 kHz. The two can operate concurrently. The optional PDM probe also uses I2S0, so it pauses when the
DAC speaker is active.

[Makeblock's Arduino reference](https://github.com/Makeblock-official/CyberPi-Library-for-Arduino/blob/master/lib/cyberpi/src/cyberpi.cpp)

## Native layer

`audio.c` owns the DAC and I2S handles in one task (CPU1, priority 3). It opens the channels on demand
and releases them after 5 s without use. The board I2C task changes the amplifier enable alongside the
display outputs. The audio task stops the codec before releasing its clock.
Fully idle, the task sleeps on a task notification with no timeout, so a silent robot has no wakeups. While
playing it wakes once per 10 ms DMA block. The engine (`audio_synth.c`, pure C, host-tested):

- PCM ring: 32 KiB (16384 samples = 1 s at 16 kHz) in PSRAM. The consumer side is lock-free; producers (Python,
  the speech stream) are serialised by a mutex. A dry ring is silence; if the producer had not ended the stream it
  counts one underrun (`audio_status()['underruns']`). The I2S driver also uses `auto_clear_after_cb`, so the DMA
  never repeats a stale buffer.
- Synthesizer: notes (sine, square, triangle, optional linear sweep, ADSR, rest) queued in a 32-entry ring and
  rendered inside the playback task, mixed with the PCM and scaled by the software volume. Integer only, no
  allocation after start-up (the engine and rings are allocated on first use).
- Built-in effects use compact note scores with default envelope fields omitted. The 34 notes in the emoji
  library store 186 parameters and play for 5.28 seconds. Storing the same duration as 16 kHz, 16-bit mono
  PCM would use 168,960 bytes. The complete audio helper compiles to about 2.6 KB with MicroPython 1.29.
  The renderer uses a shared sine table with integer interpolation.
- Volume: quadratic curve, 0..100 (default 60).
- Microphone: capture ring 32 KiB; `mic_level()` is the RMS about the mean over the last 100 ms (ten 10 ms slots,
  offset-insensitive); the microphone runs only while it is being used and stops after 5 s.

### `native_core` functions

| Function | Meaning |
|---|---|
| `audio_pins(dout=, din=, mic_mode=, bck=, ws=, mic_clk=, mic_slot=)` | Get or set pins (`dout=-1` unset); returns the settings. Defaults are bck 13, ws 14, dout 25, din 35, `'i2s'` and slot `'right'`. Changing a pin releases the hardware; it is re-acquired on use. |
| `audio_tone(hz, ms, wave=0, hz_end=0, amp=100, attack_ms=0, decay_ms=0, sustain=0, release_ms=0)` | Queue a note (wave 0 sine, 1 square, 2 triangle; hz 0 is a rest). Returns False when the queue is full. Defaults: attack min(5 ms, ms/4), release min(30 ms, ms/3). |
| `audio_play(pcm, rate=16000, end=True)` | Queue s16le mono PCM, linearly resampled from `rate`; returns the input samples accepted (the ring holds 1 s). |
| `audio_stop()`, `audio_volume([v])`, `audio_status()` | Stop (waits until dropped), volume, state dict (`busy`, `tx`, `rx`, `buffered`, `underruns`, `mic_overruns`, `error`, `pins`). |
| `audio_probe_tone(dout_pin, hz=1000, ms=600, force=False)` | Plays a tone on one candidate pin, then releases the hardware and restores the configured pin. |
| `mic_level()` | RMS 0..32767 over the last 100 ms; starts the microphone (waits up to 250 ms for the first window). |
| `mic_read(n_samples, flush=False)` | Up to `n_samples` buffered samples as bytes (s16le), never blocks; `flush` drops the backlog first. |
| `mic_probe(mode, windows=5, window_ms=200)` | Runs the microphone in `'i2s'` or `'pdm'` mode and returns RMS per window. |

Firmware profile: built with the physical profile by default (`OPENMBOT_AUDIO=0` removes it). The speech stream is
included with Link TCP.

## Bench verification

Enter USB maintenance for on-device diagnostics. Set `native_core.audio_volume(30)` and queue
`native_core.audio_tone(1000, 900)`. Read the microphone with `native_core.mic_read()` while the tone plays.
To verify that the microphone also responds to an external source, play a known tone from a separate speaker.

The USB bench candidate captured workstation tones at 880, 1320 and 1640 Hz. It captured its own 1000 and
1640 Hz tones at about 76 and 61 dB above nearby FFT bins. A separate webcam microphone detected both
robot tones. The concurrent capture check covers short tones.

Normal startup hit a MicroPython compiler fault on the installed `selftest.py`. With that exact file
precompiled by MicroPython 1.29.0's `mpy-cross`, the candidate joined Wi-Fi and the signed MAVLink speaker
test reported driver error 0. The boot self-test's motor check was disabled for that bench run. The temporary
bytecode was removed and the original source and settings were restored. The previous confirmed
slot answered the authenticated Wi-Fi OTA status request after rollback.

### Over Wi-Fi (MAVLink, no USB)

`python scripts/audio_probe.py speaker --wifi HOST` runs a diagnostic with the signed command
`MAV_CMD_USER_4` (31013): param1 = data pin (5, 25, 27; 26 only with param4 = 1, the explicit LCD-MISO override;
-1 clears the saved pin), param2 = Hz (50..8000), param3 = ms (50..5000, or 0 = no tone, store/clear only),
param5 = 1 keeps the pin active and stores it in NVS (`openmbot/spkpin`), 0 restores the previous pin after the tone.
Unsigned: refused; armed, driving or a test already running: refused (busy). The ack comes when the test starts
(the tone plays on its own task, so the MAVLink task never stalls); the outcome is `om_spkerr` (-1 while running,
else the audio driver error, 0 ok) and the active pin is `om_spkpin` (NAMED_VALUE_INT, 1 Hz) and
`native_core.health()['audio']` (`dout`, `error`, `test`). The stored pin is applied at the first audio use after
boot (before any `audio_pins` call), so emoji sounds and `beep` work after a reboot with no startup script.
`--save PIN` stores a pin without playing. `MavlinkRobot.audio_test(pin, hz, ms, keep=False)` is the host method.

### Onboard parking alert

The dashboard's **Park sound** switch also enables the CyberPi speaker on a robot that supports
the signed `MAV_CMD_USER_5` (31014). Parameter 1 gives the enable duration in milliseconds (1–2000),
or zero to silence it. The alert expires if the dashboard stops renewing it. The C audio task
reads the onboard sonar cache and synthesizes each tone locally. The interval varies from
850 ms at 40 cm to 150 ms at 8 cm. Sound stops above 44 cm or when the sonar data is stale.
Parking sounds yield to other playback and follow the current speaker volume.

The parking alert uses 1 kHz at amplitude 28. In a stationary CyberPi microphone sweep with
speaker volume at 59%, this setting measured 49.4 dB above the ambient level at 1 kHz, with a
peak of −9.8 dBFS and no clipped samples. For a USB maintenance bench test, record a quiet
baseline and play the same envelope directly with
`native_core.audio_tone(1000, 85, 0, 0, 28, 8, 24, 70, 28)`. Use `native_core.mic_read()`
to check peak level, clipping, and decay.
See the [onboard behavior plan](BEHAVIOR.md) for additional expressions.

### Speaker tuning from the onboard microphone

A 15-frequency sweep at volume 60 and note amplitude 55 showed a strong response around 1–1.2 kHz.
Relative to 1 kHz, 500 Hz was about 36 dB down and 1.16 kHz was about 0.6 dB up. For a 1 kHz
tone at amplitude 90, volume 45 peaked at −3.4 dBFS without clipping in the microphone capture.
Volumes 60, 70, and 80 clipped that test signal at the microphone. These are measurements of
the onboard speaker-to-microphone path, including the microphone and the chassis.

- Use volume 45 as a baseline for loud effects and near-full-scale audio. Volume 60 works with
  moderate note amplitudes such as the parking alert's 28.
- For recorded audio, start with a 350 Hz high-pass filter and a −4 dB bell at 1.1 kHz (Q ≈ 2).
  Keep the source peak around −6 dBFS while comparing the result by ear at driving distance.
  These EQ settings are starting points from the sweep and have not been tested on speech.
- The ESP32 already drives the speaker via I2S0 DMA and its 8-bit DAC. Its hardware cosine
  generator can render a continuous single tone, but uses the same DAC channel as the DMA path.
  The integer synthesizer covers short effects with envelopes and chirps on the existing path.
  For optional real-time EQ, ESP-DSP provides ESP32-optimized CPU routines.
  [ESP-IDF DAC guide](https://docs.espressif.com/projects/esp-idf/en/release-v5.5/esp32/api-reference/peripherals/dac.html)
  [ESP-DSP library](https://docs.espressif.com/projects/esp-dsp/en/latest/esp32/esp-dsp-library.html)

## Python API (`/audio.py`)

| Call | Meaning |
|---|---|
| `audio.pins(**kw)` | `native_core.audio_pins` |
| `audio.beep(hz=1000, ms=100, wave='sine', wait=False)` | One note |
| `audio.tone(hz, ms, hz_end=0, wave='sine', amp=100, attack=0, decay=0, sustain=0, release=0)` | Queued note or sweep |
| `audio.rest(ms)` | Queued silence |
| `audio.play(pcm, rate=16000, wait=True)` | s16le mono PCM, blocking until queued (and played with `wait`) |
| `audio.emoji(name_or_char, wait=False)` | Emoji sound, see below |
| `audio.volume([0..100])`, `audio.stop()`, `audio.busy()`, `audio.wait()` | Control |
| `audio.level()` | Microphone RMS over 100 ms |
| `audio.record(seconds)` | 16 kHz s16le mono bytes |

Install `audio.py` next to `lights.py` (`/audio.py`).

### Emoji sounds

Procedural, no samples; each is a few queued notes rendered in C. Names and characters (the U+FE0F variation
selector is ignored; a few extra emoji are aliases):

| Name | Emoji | Design |
|---|---|---|
| `happy` | 😀 | chirp up 600 to 1000 Hz, then 900 to 1500 Hz |
| `sad` | 😢 | slide down 700 to 280 Hz, 450 ms |
| `surprised` | 😮 | two tones, 500 Hz then 1000 Hz |
| `alert` | ⚠️ | triple 1.8 kHz square beep |
| `sleepy` | 😴 | soft triangle hum falling 420 to 190 Hz |
| `wake` | 👋 | rising arpeggio C5 E5 G5 C6 |
| `error` | ❌ | low square buzz, 150 Hz then 110 Hz |
| `ok` | ✅ | ding at 1568 Hz, fast attack and a long linear decay to silence |
| `love` | ❤️ | warble 700/950 Hz |
| `laugh` | 😂 | staccato falling triangle notes |

Later hook (not wired now): `lights.character` could call `audio.emoji(...)` when the robot changes mood
(for example `'wake'` on start, `'alert'` on a stop, `'sleepy'` when idle); keep it optional and in a `try`, so the
LEDs never depend on audio.

## Speech

On-device TTS is too large, so speech is rendered on the host and streamed:

```
python scripts/say.py "hello" --host 10.42.0.230 --key ~/.config/openmbot/link.key
robot.say("hello")        # NativeRobot connected with connect_tcp
```

`openmbot/speech.py` uses piper (when `piper` and `OPENMBOT_PIPER_MODEL=/path/voice.onnx` exist) or
espeak-ng/espeak, whichever is installed (`--backend` selects), converts to 16 kHz mono s16le and streams it. With
no engine it raises `SpeechError("no TTS engine found: install espeak-ng ...")`. `--render-only FILE` writes the PCM
without a robot.

### Stream protocol (TCP 7449)

A third port next to Link TCP 7447 and OTA 7448, enabled by the fourth argument of
`native_core.link_tcp_start(7447, key, 7448, 7449)` (`main_wifi.py` does this; firmware without audio falls back to
three arguments). It reuses the Link TCP handshake and key unchanged ([LINK-TCP.md](LINK-TCP.md)): a bad key is closed
without a reply. LAN only, authenticated and integrity-protected, not encrypted. A speech connection never evicts
the Link session and never touches motion; a new authenticated connection replaces the old one.

Records after the handshake, both directions: `len` (uint16 LE, 1..1025) | `payload` | `tag` (8 bytes), with
`tag = HMAC(SK, dir | ctr | len | payload)[:8]`, `dir` 5 client to server and 6 server to client, `ctr` a per-direction
uint32 from 0 (different directions from Link 1/2 and OTA 3/4, so records cannot be replayed across services). A bad
tag, length or counter closes the connection. Client payload `op | args`:

| op | args | effect |
|---|---|---|
| `0x01` BEGIN | rate uint16 LE, must be 16000 | start; reply status |
| `0x02` PCM | 2..1024 bytes of s16le, whole samples | queue to the PCM ring; no reply |
| `0x03` END | none | reply (status 0) once everything has been played, plus a 150 ms DMA tail |
| `0x04` STATUS | none | reply status and free ring bytes (uint32 LE) |
| `0x05` STOP | none | drop queued sound; reply status |

Status 0 OK, 1 bad request, 2 unexpected operation, 3 timeout (30 s idle, 120 s to drain), 4 audio unavailable.
Flow control is TCP's: the robot reads from the socket only while the ring has room for a full chunk, so the host
blocks in `send` and the ring never overflows. Speech is queued after anything already playing.

Out of scope: a robot-side `audio.say()` that asks the host for speech (it needs a host service to call back; the
robot has no outbound channel to it today). For now, speak from the host with `robot.say(...)` or `scripts/say.py`.

## Power

Silent: the task blocks without timeout. After the last sound the speaker channel idles (zeros) for 5 s and is then
deleted, the data-out pin reset and the amplifier hook called with `False`. The microphone stops 5 s after its last
API call. Allocation happens once on first use (about 70 KiB of PSRAM, one 8 KiB task stack); nothing is allocated in
the playback loop.

## Tests

`tests/test_audio.py`: the C synthesizer and mixer compiled on the host (frequency by zero crossings, sweeps,
envelope, volume, underrun is silence, level meter), emoji table completeness, stream framing and a scripted-robot
client round trip, `speech.py` with a fake backend and fake subprocess, the probe script flow and static guards
(no allocation or float in the playback and render paths, task core/priority, new I2S driver only, stream buffers).
Not covered without hardware: the actual sound, the pin and microphone answers, DMA timing.
