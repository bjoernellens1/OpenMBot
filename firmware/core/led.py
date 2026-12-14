# OpenMBot LED bar API for the CyberPi (5 RGB LEDs). Install as /led.py. Docs: docs/LED.md.
# Any write claims the LEDs from the status display; release() hands them back.
# All functions raise ValueError on bad input.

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
