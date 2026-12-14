"""CyberPi speaker and microphone: beeps, emoji sounds, PCM playback, recording (docs/AUDIO.md).

Install as /audio.py. The synthesizer, ring and I2S driver live in native_core (C); this module only
queues short notes, so a sound costs no Python time while it plays. The speaker data-out pin and the
microphone mode are unconfirmed on the hardware: set them with audio.pins(...) after the probe.
"""
import time

import native_core as _core

RATE = 16000
WAVES = {"sine": 0, "square": 1, "triangle": 2}

try:
    _sleep_ms = time.sleep_ms
except AttributeError:  # host tests
    def _sleep_ms(ms):
        time.sleep(ms / 1000)

# Emoji sounds: each is a tuple of notes (hz, hz_end, ms, wave, amp, attack, decay, sustain, release).
# hz 0 is a rest. Procedural, no samples; the C synthesizer renders them while Python is free.
_SINE, _SQR, _TRI = 0, 1, 2
SOUNDS = {
    "happy": ((600, 1000, 110, _SINE, 100, 0, 0, 0, 0), (900, 1500, 140, _SINE, 100, 0, 0, 0, 0)),
    "sad": ((700, 280, 450, _SINE, 80, 20, 0, 0, 120),),
    "surprised": ((500, 0, 80, _SINE, 100, 0, 0, 0, 0), (0, 0, 30, 0, 0, 0, 0, 0, 0),
                  (1000, 0, 180, _SINE, 100, 0, 0, 0, 0)),
    "alert": ((1800, 0, 90, _SQR, 60, 0, 0, 0, 0), (0, 0, 70, 0, 0, 0, 0, 0, 0),
              (1800, 0, 90, _SQR, 60, 0, 0, 0, 0), (0, 0, 70, 0, 0, 0, 0, 0, 0),
              (1800, 0, 90, _SQR, 60, 0, 0, 0, 0)),
    "sleepy": ((420, 300, 600, _TRI, 50, 120, 0, 0, 150), (300, 190, 700, _TRI, 40, 80, 0, 0, 300)),
    "wake": ((523, 0, 90, _SINE, 100, 0, 0, 0, 0), (659, 0, 90, _SINE, 100, 0, 0, 0, 0),
             (784, 0, 90, _SINE, 100, 0, 0, 0, 0), (1047, 0, 220, _SINE, 100, 0, 0, 0, 0)),
    "error": ((150, 0, 220, _SQR, 70, 0, 0, 0, 0), (0, 0, 40, 0, 0, 0, 0, 0, 0),
              (110, 0, 320, _SQR, 70, 0, 0, 0, 0)),
    "ok": ((1568, 0, 380, _SINE, 100, 2, 340, 0, 20),),
    "love": ((700, 950, 110, _SINE, 70, 0, 0, 0, 0), (950, 700, 110, _SINE, 70, 0, 0, 0, 0),
             (700, 950, 110, _SINE, 70, 0, 0, 0, 0), (950, 650, 220, _SINE, 70, 0, 0, 0, 0)),
    "laugh": ((520, 0, 70, _TRI, 90, 0, 0, 0, 0), (0, 0, 45, 0, 0, 0, 0, 0, 0),
              (480, 0, 70, _TRI, 90, 0, 0, 0, 0), (0, 0, 45, 0, 0, 0, 0, 0, 0),
              (440, 0, 70, _TRI, 90, 0, 0, 0, 0), (0, 0, 45, 0, 0, 0, 0, 0, 0),
              (400, 0, 70, _TRI, 90, 0, 0, 0, 0), (0, 0, 45, 0, 0, 0, 0, 0, 0),
              (360, 0, 120, _TRI, 90, 0, 0, 0, 0)),
}
# Emoji characters and aliases (the variation selector U+FE0F is stripped before lookup).
ALIASES = {
    "\U0001F600": "happy", "\U0001F642": "happy", "\U0001F603": "happy",
    "\U0001F622": "sad", "\U0001F62D": "sad",
    "\U0001F62E": "surprised", "\U0001F632": "surprised",
    "⚠": "alert", "\U0001F6A8": "alert",
    "\U0001F634": "sleepy",
    "\U0001F44B": "wake",
    "❌": "error", "⛔": "error",
    "✅": "ok", "\U0001F44D": "ok",
    "❤": "love", "\U0001F60D": "love",
    "\U0001F602": "laugh", "\U0001F923": "laugh",
}


def _wave(w):
    return WAVES[w] if isinstance(w, str) else int(w)


def pins(**kw):
    """Get or set audio_pins(dout=, din=, mic_mode='i2s'|'pdm', bck=, ws=, mic_clk=, mic_slot=)."""
    return _core.audio_pins(**kw)


def tone(hz, ms, hz_end=0, wave="sine", amp=100, attack=0, decay=0, sustain=0, release=0):
    """Queue a note (a sweep to hz_end when given) with an optional ADSR; returns False if the queue is full."""
    return _core.audio_tone(int(hz), int(ms), _wave(wave), int(hz_end), int(amp), int(attack), int(decay),
                            int(sustain), int(release))


def rest(ms):
    return _core.audio_tone(0, int(ms), 0, 0, 0)


def beep(hz=1000, ms=100, wave="sine", wait=False):
    ok = tone(hz, ms, wave=wave)
    if wait:
        _wait(ms + 500)
    return ok


def busy():
    return _core.audio_status()["busy"]


def _wait(timeout_ms=10000):
    waited = 0
    while busy() and waited < timeout_ms:
        _sleep_ms(10)
        waited += 10


wait = _wait


def stop():
    _core.audio_stop()


def volume(percent=None):
    """Software volume 0..100 (quadratic curve); no argument reads it."""
    return _core.audio_volume() if percent is None else _core.audio_volume(int(percent))


def play(pcm, rate=RATE, wait=True):
    """Play signed 16-bit little-endian mono PCM. Other rates are resampled; blocks until queued
    (and, with wait, played) because the ring holds one second."""
    view = memoryview(pcm)
    total = len(view) // 2
    done = 0
    stalled = 0
    while done < total:
        taken = _core.audio_play(view[done * 2:], rate, True)
        if taken:
            done += taken
            stalled = 0
        else:
            _sleep_ms(10)
            stalled += 10
            if stalled > 5000:
                raise OSError("audio ring is not draining")
    if wait:
        _wait(total * 1000 // rate + 1500)
    return done


def emoji(name, wait=False):
    """Play an emoji sound by name ('happy') or character ('\U0001F600'). Raises KeyError if unknown."""
    key = name.replace("️", "")
    key = ALIASES.get(key, key)
    notes = SOUNDS[key]
    for n in notes:
        if not _core.audio_tone(n[0], n[2], n[3], n[1], n[4], n[5], n[6], n[7], n[8]):
            raise OSError("audio note queue full")
    if wait:
        _wait(sum(n[2] for n in notes) + 600)


def names():
    return sorted(SOUNDS)


def level():
    """Microphone RMS over the last 100 ms (0..32767). The first call starts the microphone."""
    return _core.mic_level()


def _ms():
    return time.ticks_ms() if hasattr(time, "ticks_ms") else int(time.monotonic() * 1000)


def _diff(a, b):
    return time.ticks_diff(a, b) if hasattr(time, "ticks_diff") else a - b


def record(seconds):
    """Record 16 kHz s16le mono PCM; returns bytes. Blocks for `seconds`."""
    want = int(seconds * RATE)
    out = bytearray()
    _core.mic_read(0, True)  # starts the microphone and drops stale samples
    deadline = _ms() + int(seconds * 1000) + 1500
    while len(out) < want * 2 and _diff(deadline, _ms()) > 0:
        chunk = _core.mic_read(min(2048, want - len(out) // 2))
        if chunk:
            out += chunk
        else:
            _sleep_ms(10)
    return bytes(out)
