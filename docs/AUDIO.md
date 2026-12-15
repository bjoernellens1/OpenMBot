# Audio: speaker, microphone, emoji sounds and speech

Low-level drivers in native Core (`firmware/core/drivers/audio.c`, `audio_synth.c`), a high-level Python API
(`/audio.py`, `firmware/core/audio.py`) and host-side speech. Everything that depends on unconfirmed pins is a
runtime setting plus a probe, so the first hardware session can settle it without rebuilding.

## Hardware facts and unknowns

Known (owner's pinout notes): the speaker is on I2S1 output with bit clock on GPIO13 (`I2S1O_BCK`) and word
select on GPIO14 (`I2S1O_WS`); GPIO35 (input only) carries `I2S1I_DATA_IN15`, the microphone data.

Not known, hence configurable and probeable:

| Unknown | Candidates | How it is handled |
|---|---|---|
| Speaker data-out pin | GPIO5, GPIO27, maybe GPIO25 and GPIO26 | `native_core.audio_pins(dout=N)`; `audio_probe_tone` finds it by ear |
| GPIO26 | Routed as HSPIQ but driven as an output; the firmware already uses it as the LCD SPI MISO (`status_display.py`) | Probing refuses 26 and every other pin in use (2, 4, 12, 15, 18, 19, 21) unless `force=True` |
| Amplifier enable | Possibly an AW9523B expander pin | Not driven. `openmbot_audio_amp(bool)` is a weak hook called when the speaker channel starts/stops; implement it next to `board_io.c` once the pin is known. If a probe tone is silent on every candidate, suspect this first (`native_core.expander_inputs()` helps) |
| Microphone type | I2S or PDM; clock shared with BCK/WS or its own | `audio_pins(mic_mode='i2s'|'pdm', mic_clk=, mic_slot='left'|'right')`; `mic_probe(mode)` compares modes |

Design consequence: I2S standard mode runs the speaker (TX) and, if wanted, the microphone (RX) full duplex on I2S1
with shared BCK/WS (16 kHz, 16-bit, stereo slots; mono sound is written to both slots, the microphone picks the
left or right slot). PDM mode uses I2S0 (the only ESP32 port with PDM RX) with `mic_clk` (default: the WS pin) and
GPIO35 as data. The speaker is stopped while a probe needs the clock pins, so the two never fight over GPIO14.

## Native layer

`audio.c` owns every I2S handle in one task (CPU1, priority 3). It creates the channels when sound or the
microphone is wanted and deletes them, resets the data-out pin and calls the amplifier hook after 5 s without use.
Fully idle, the task sleeps on a task notification with no timeout, so a silent robot has no wakeups. While
playing it wakes once per 10 ms DMA block. The engine (`audio_synth.c`, pure C, host-tested):

- PCM ring: 32 KiB (16384 samples = 1 s at 16 kHz) in PSRAM. The consumer side is lock-free; producers (Python,
  the speech stream) are serialised by a mutex. A dry ring is silence; if the producer had not ended the stream it
  counts one underrun (`audio_status()['underruns']`). The I2S driver also uses `auto_clear_after_cb`, so the DMA
  never repeats a stale buffer.
- Synthesizer: notes (sine, square, triangle, optional linear sweep, ADSR, rest) queued in a 32-entry ring and
  rendered inside the playback task, mixed with the PCM and scaled by the software volume. Integer only, no
  allocation after start-up (the engine and rings are allocated on first use).
- Volume: quadratic curve, 0..100 (default 60).
- Microphone: capture ring 32 KiB; `mic_level()` is the RMS about the mean over the last 100 ms (ten 10 ms slots,
  offset-insensitive); the microphone runs only while it is being used and stops after 5 s.

### `native_core` functions

| Function | Meaning |
|---|---|
| `audio_pins(dout=, din=, mic_mode=, bck=, ws=, mic_clk=, mic_slot=)` | Get or set pins (`dout=-1` unset); returns the settings. Defaults: bck 13, ws 14, dout unset, din 35, `'i2s'`, slot `'left'`. Changing a pin releases the hardware; it is re-acquired on use. |
| `audio_tone(hz, ms, wave=0, hz_end=0, amp=100, attack_ms=0, decay_ms=0, sustain=0, release_ms=0)` | Queue a note (wave 0 sine, 1 square, 2 triangle; hz 0 is a rest). Returns False when the queue is full. Defaults: attack min(5 ms, ms/4), release min(30 ms, ms/3). |
| `audio_play(pcm, rate=16000, end=True)` | Queue s16le mono PCM, linearly resampled from `rate`; returns the input samples accepted (the ring holds 1 s). |
| `audio_stop()`, `audio_volume([v])`, `audio_status()` | Stop (waits until dropped), volume, state dict (`busy`, `tx`, `rx`, `buffered`, `underruns`, `mic_overruns`, `error`, `pins`). |
| `audio_probe_tone(dout_pin, hz=1000, ms=600, force=False)` | Plays a tone on one candidate pin, then releases the hardware and restores the configured pin. |
| `mic_level()` | RMS 0..32767 over the last 100 ms; starts the microphone (waits up to 250 ms for the first window). |
| `mic_read(n_samples, flush=False)` | Up to `n_samples` buffered samples as bytes (s16le), never blocks; `flush` drops the backlog first. |
| `mic_probe(mode, windows=5, window_ms=200)` | Runs the microphone in `'i2s'` or `'pdm'` mode and returns RMS per window. |

Firmware profile: built with the physical profile by default (`OPENMBOT_AUDIO=0` removes it). The speech stream is
included with Link TCP.

## Probe procedure (first hardware session)

Needs USB (the script uses `scripts/robot_repl.py`, which enters maintenance, so motion is blocked, and resets the
robot afterwards). Never run it while someone is driving.

1. `python scripts/audio_probe.py speaker` plays a 1 kHz tone on GPIO5, 27 and 25 in turn, announcing each pin and
   waiting for you; answer `y` when you hear it. GPIO26 is skipped unless you add `--allow-26` (it is the LCD SPI MISO;
   expect the LCD to glitch while it is driven). Use `--pins` to try others.
2. Silent on every pin: the amplifier enable is probably off. Compare `native_core.expander_inputs()` and the notes,
   then implement `openmbot_audio_amp`.
3. `python scripts/audio_probe.py mic` runs `mic_probe('i2s')` then `mic_probe('pdm')`: stay silent for the first
   windows, then speak or clap. The right mode shows clearly larger RMS values while you make noise; 0 or a flat
   value means no data. If neither works the microphone clock may be a different pin (`mic_clk=`) or the slot the
   other one (`mic_slot='right'`).
4. Record the result in `/main.py` (or the startup script): `native_core.audio_pins(dout=27, mic_mode='i2s')`.
   Defaults can be changed in `audio.c` once confirmed.

### Over Wi-Fi (MAVLink, no USB)

`python scripts/audio_probe.py speaker --wifi HOST` runs the same listening flow with the signed command
`MAV_CMD_USER_4` (31013): param1 = data pin (5, 25, 27; 26 only with param4 = 1, the explicit LCD-MISO override;
-1 clears the saved pin), param2 = Hz (50..8000), param3 = ms (50..5000, or 0 = no tone, store/clear only),
param5 = 1 keeps the pin active and stores it in NVS (`openmbot/spkpin`), 0 restores the previous pin after the tone.
Unsigned: refused; armed, driving or a test already running: refused (busy). The ack comes when the test starts
(the tone plays on its own task, so the MAVLink task never stalls); the outcome is `om_spkerr` (-1 while running,
else the I2S error, 0 ok) and the active pin is `om_spkpin` (NAMED_VALUE_INT, 1 Hz) and
`native_core.health()['audio']` (`dout`, `error`, `test`). The stored pin is applied at the first audio use after
boot (before any `audio_pins` call), so emoji sounds and `beep` work after a reboot with no startup script.
`--save PIN` stores a pin without playing. `MavlinkRobot.audio_test(pin, hz, ms, keep=False)` is the host method.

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
