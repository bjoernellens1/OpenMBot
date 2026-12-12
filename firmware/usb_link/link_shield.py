"""Optional read-only starter-shield provider for a CyberPi CONTROL image."""

import time

from makeblock.mbuild import engine, frame
from makeblock.mbuild.transport import UARTTransport


_bus = UARTTransport(timeout=80)
_shield = engine.Device(0x6707, _bus, block=1)
_battery_request = _shield.encode("power_get_battery_level")
_encoder_requests = tuple(_shield.encode("encoder_motor_get_positon", port) for port in (1, 2))


def _read_payload(request, reply_size):
    try:
        waiting = _bus.uart.any()
        if waiting:
            _bus.read(waiting)
        if _bus.write(request) != len(request):
            return None
        data = _bus.read(reply_size)
    except OSError:
        return None
    if not data:
        return None
    for payload in frame.FrameParser().feed(data):
        if len(payload) == reply_size - 3 and payload[:4] == request[1:5]:
            return payload[4:]
    return None


def read_battery():
    """Return receipt ticks with a percentage, or None when no valid reply arrives."""
    payload = _read_payload(_battery_request, 8)
    return time.ticks_ms(), payload[0] if payload is not None and payload[0] <= 100 else None


def _read_encoder(index):
    payload = _read_payload(_encoder_requests[index], 13)
    if payload is None or payload[0] != index or payload[-1] > 0x0F:
        return None
    angle = 0
    for group_index, group in enumerate(payload[1:]):
        if group > 0x7F:
            return None
        angle |= group << (7 * group_index)
    return angle - (1 << 32) if angle & (1 << 31) else angle


def read_encoders():
    """Read raw angles in degrees and stamp receipt after both wheel queries."""
    left = _read_encoder(0)
    right = _read_encoder(1)
    return time.ticks_ms(), left, right
