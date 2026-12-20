# OpenMBot LED bar API for the CyberPi (5 RGB LEDs). Install as /led.py. Docs: docs/LED.md.
# Any write claims the LEDs from the status display; release() hands them back.
# All functions raise ValueError on bad input.

import math
import time

try:
    import _thread
except ImportError:  # host without threads; play() reports OSError
    _thread = None

# MicroPython time base, with a CPython fallback so tests run on the host.
try:
    _ticks = time.ticks_ms
    _tdiff = time.ticks_diff
    _sleep_ms = time.sleep_ms
except AttributeError:
    def _ticks():
        return int(time.monotonic() * 1000)

    def _tdiff(a, b):
        return a - b

    def _sleep_ms(ms):
        time.sleep(ms / 1000.0)

_NAMES = {
    "red": (255, 0, 0), "green": (0, 255, 0), "blue": (0, 0, 255),
    "yellow": (255, 200, 0), "cyan": (0, 255, 255), "purple": (160, 0, 255),
    "white": (255, 255, 255), "orange": (255, 100, 0), "black": (0, 0, 0),
}
_COUNT = 5
_colours = [(0, 0, 0)] * _COUNT
_native = None


def _core():
    global _native
    if _native is None:
        import native_core
        if not hasattr(native_core, "leds"):
            raise OSError("native LED driver not available")
        _native = native_core
    return _native


def _byte(value):
    if type(value) is not int or not 0 <= value <= 255:
        raise ValueError("colour component must be an int 0..255")
    return value


def _colour(value):
    """(r, g, b) from a colour name or a 3-sequence of ints 0..255."""
    if isinstance(value, str):
        key = value.strip().lower()
        if key not in _NAMES:
            raise ValueError("unknown colour: " + value)
        return _NAMES[key]
    try:
        r, g, b = value
    except (TypeError, ValueError):
        raise ValueError("colour must be a name or (r, g, b)")
    return (_byte(r), _byte(g), _byte(b))


def _ids(id):
    if id == "all":
        return range(_COUNT)
    if type(id) is int and 1 <= id <= _COUNT:
        return (id - 1,)
    raise ValueError("id must be 'all' or 1..5")


def _apply():
    flat = []
    for colour in _colours:
        flat.extend(colour)
    core = _core()
    core.leds_owner("app")
    core.leds(tuple(flat), True)


def on(r, g, b, id="all"):
    colour = (_byte(r), _byte(g), _byte(b))
    targets = _ids(id)
    for i in targets:
        _colours[i] = colour
    _apply()


def off(id="all"):
    on(0, 0, 0, id)


def set_bri(value):
    if type(value) is not int or not 0 <= value <= 100:
        raise ValueError("brightness must be an int 0..100")
    _core().leds_brightness(value)


def get_bri():
    return _core().leds_brightness()


def show(spec):
    """show('red green blue') or show([(r, g, b), ...]); up to 5 colours, rest black."""
    try:
        items = spec.split() if isinstance(spec, str) else list(spec)
    except TypeError:
        raise ValueError("give a colour string or a list of colours")
    if not 1 <= len(items) <= _COUNT:
        raise ValueError("give 1..5 colours")
    parsed = [_colour(item) for item in items]
    parsed.extend([(0, 0, 0)] * (_COUNT - len(parsed)))
    _colours[:] = parsed
    _apply()


def move(step=1):
    """Rotates the colours by `step` positions (positive = towards LED 5)."""
    if type(step) is not int:
        raise ValueError("step must be an int")
    step %= _COUNT
    _colours[:] = _colours[-step:] + _colours[:-step] if step else _colours
    _apply()


def claim():
    """Takes the LEDs from the status display without changing them."""
    _core().leds_owner("app")


def release():
    """Gives the LEDs back to the status display."""
    core = _core()
    core.leds(tuple([0] * 15), True)
    core.leds_owner("status")


# --- animation presets -------------------------------------------------------

PRESETS = ("rainbow", "breathe", "breathe_all", "scanner", "police", "sunrise")

# sunrise keyframes: (seconds, colour)
_SUNRISE = (
    (0.0, (0, 0, 0)),
    (8.0 / 3.0, (255, 0, 0)),
    (16.0 / 3.0, (255, 100, 0)),
    (8.0, (255, 220, 180)),  # warm white, held from 8 s on
)


def _clamp_byte(value):
    v = int(value)
    if v < 0:
        return 0
    if v > 255:
        return 255
    return v


def _hsv_rgb(h, s, v):
    """(r, g, b) 0..255 from hue in turns and saturation/value 0..1."""
    h = h - int(h) if h >= 0 else h - math.floor(h)
    sextant = int(h * 6.0) % 6
    frac = h * 6.0 - int(h * 6.0)
    p = v * (1.0 - s)
    q = v * (1.0 - s * frac)
    t = v * (1.0 - s * (1.0 - frac))
    if sextant == 0:
        rgb = (v, t, p)
    elif sextant == 1:
        rgb = (q, v, p)
    elif sextant == 2:
        rgb = (p, v, t)
    elif sextant == 3:
        rgb = (p, q, v)
    elif sextant == 4:
        rgb = (t, p, v)
    else:
        rgb = (v, p, q)
    return (_clamp_byte(rgb[0] * 255.0), _clamp_byte(rgb[1] * 255.0), _clamp_byte(rgb[2] * 255.0))


def _breathe_level(t):
    """20..220, one slow pulse every 2*pi/2.1 seconds."""
    return 20.0 + 200.0 * (0.5 - 0.5 * math.cos(t * 2.1))


def _frame_rainbow(t):
    leds = []
    for i in range(_COUNT):
        leds.extend(_hsv_rgb(0.4 * t - 0.2 * i, 1.0, 1.0))
    return leds


def _frame_breathe(t):
    level = _clamp_byte(_breathe_level(t))
    leds = [0] * 15
    leds[6] = leds[7] = leds[8] = level  # LED 3 only, white
    return leds


def _frame_breathe_all(t):
    level = _clamp_byte(_breathe_level(t))
    leds = []
    for i in range(_COUNT):
        leds.extend((0, level, level))  # cyan
    return leds


def _frame_scanner(t):
    # Head ping-pongs across the bar (one sweep per 0.9 s) with a fading tail.
    phase = (t / 0.9) % 2.0
    pos = phase if phase < 1.0 else 2.0 - phase
    pos *= 2.0  # 0..4
    leds = []
    for i in range(_COUNT):
        d = pos - i
        if d < 0.0:
            d = -d
        leds.extend((_clamp_byte(255.0 - 105.0 * d), 0, 0))
    return leds


def _frame_police(t):
    # 3 Hz alternation: half a cycle is 1/6 s. LED 3 stays off.
    leds = [0] * 15
    if int(t * 6.0) % 2 == 0:
        leds[0] = leds[3] = 255  # LEDs 1-2 red
        leds[11] = leds[14] = 255  # LEDs 4-5 blue
    else:
        leds[2] = leds[5] = 255  # LEDs 1-2 blue
        leds[9] = leds[12] = 255  # LEDs 4-5 red
    return leds


def _frame_sunrise(t):
    if t >= 8.0:
        colour = _SUNRISE[-1][1]
    else:
        colour = (0, 0, 0)
        for k in range(len(_SUNRISE) - 1):
            t0, c0 = _SUNRISE[k]
            t1, c1 = _SUNRISE[k + 1]
            if t0 <= t <= t1:
                f = (t - t0) / (t1 - t0)
                mix = [int(c0[j] + (c1[j] - c0[j]) * f) for j in range(3)]
                colour = (mix[0], mix[1], mix[2])
                break
    return list(colour) * _COUNT


def preset_frame(name, t):
    """One frame of a preset: 15 ints 0..255, `t` in seconds. Pure."""
    if name == "rainbow":
        return _frame_rainbow(t)
    if name == "breathe":
        return _frame_breathe(t)
    if name == "breathe_all":
        return _frame_breathe_all(t)
    if name == "scanner":
        return _frame_scanner(t)
    if name == "police":
        return _frame_police(t)
    if name == "sunrise":
        return _frame_sunrise(t)
    raise ValueError("unknown preset: " + str(name))


_playing = None
_stop_req = False
_gen = 0


def stop():
    """Stops a running preset and hands the LEDs back to the status display."""
    global _playing, _stop_req, _gen
    if _playing is None:
        return
    _stop_req = True
    _gen += 1
    _playing = None
    release()


def playing():
    """Name of the running preset, or None."""
    return _playing


def play(name, seconds=None, fps=40):
    """Runs a preset in a background thread and returns at once.

    Stops after `seconds` (None = until stop()) or stop(); a new play() stops
    the previous one first. When it ends the LEDs are released to the status
    display. Unknown name raises ValueError.
    """
    global _playing, _stop_req, _gen
    if name not in PRESETS:
        raise ValueError("unknown preset: " + str(name))
    if type(fps) is not int or fps <= 0:
        raise ValueError("fps must be a positive int")
    stop()
    _core()  # fail early when the native driver is missing
    if _thread is None:
        raise OSError("no thread support")
    _stop_req = False
    _gen += 1
    _playing = name
    claim()
    _thread.start_new_thread(_run_preset, (name, seconds, fps, _gen))


def _run_preset(name, seconds, fps, gen):
    global _playing
    step = 1000 // fps
    if step < 1:
        step = 1
    limit = int(seconds * 1000) if seconds is not None else None
    core = _core()
    start = _ticks()
    while not _stop_req and _gen == gen:
        ms = _tdiff(_ticks(), start)
        if limit is not None and ms >= limit:
            break
        core.leds(tuple(preset_frame(name, ms / 1000.0)), True)
        _sleep_ms(step)
    if _gen == gen and not _stop_req:
        # Natural end: hand the LEDs back to the status display.
        release()
        _playing = None
