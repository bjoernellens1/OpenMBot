# OpenMBot module lights for the mBuild modules on the mBot2 shield. Install as /lights.py.
# Docs: docs/LED.md ("Module lights"). Nothing here has been observed on hardware yet.
# All functions raise ValueError on bad input and return True when the frame was queued.

_COLOURS = {
    "black": 0, "red": 1, "orange": 2, "yellow": 3, "green": 4,
    "cyan": 5, "blue": 6, "purple": 7, "white": 8,
}
_QUAD, _DUAL = 0x6320, 0x6311
_native = None


def _core():
    global _native
    if _native is None:
        import native_core
        if not hasattr(native_core, "sonar_eyes"):
            raise OSError("native module lights not available")
        _native = native_core
    return _native


def _percent(value):
    if type(value) is not int or not 0 <= value <= 100:
        raise ValueError("level must be an int 0..100")
    return value


def _block(block):
    if type(block) is not int or not 1 <= block <= 127:
        raise ValueError("block must be an int 1..127")
    return block


def eyes(level, block=1):
    """Ultrasonic eye LEDs: one level 0..100 for all, or a sequence of 8 levels."""
    if isinstance(level, (tuple, list)):
        if len(level) != 8:
            raise ValueError("need 8 levels")
        value = tuple(_percent(v) for v in level)
    else:
        value = _percent(level)
    return _core().sonar_eyes(value, _block(block))


def eyes_off(block=1):
    return eyes(0, block)


def color_light(colour, block=1, dual=False):
    """Colour sensor light: a colour name or a mode int 0..8 (mapping unverified)."""
    if isinstance(colour, str):
        key = colour.strip().lower()
        if key not in _COLOURS:
            raise ValueError("unknown colour: " + colour)
        mode = _COLOURS[key]
    elif type(colour) is int and 0 <= colour <= 8:
        mode = colour
    else:
        raise ValueError("colour must be a name or an int 0..8")
    return _core().color_light(mode, _block(block), _DUAL if dual else _QUAD)


def color_light_off(block=1, dual=False):
    return color_light("black", block, dual)
