"""Read-only mBuild providers for the disposable CyberPi QEMU image."""

import struct
import time

from makeblock.mbuild import engine, frame
from makeblock.mbuild.transport import UARTTransport


_bus = UARTTransport(timeout=80)
_shield = engine.Device(0x6707, _bus, block=1)
_battery_request = _shield.encode("power_get_battery_level")
_encoder_requests = tuple(_shield.encode("encoder_motor_get_positon", port) for port in (1, 2))
# This address matches the QEMU range peer.
try:
    _range_request = engine.Device(0x630F, _bus, block=1).encode("get_centimeter")
except engine.UnknownCommand:
    _range_request = None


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


def _unpack_u32(groups):
    if groups[-1] > 0x0F:
        return None
    value = 0
    for group_index, group in enumerate(groups):
        if group > 0x7F:
            return None
        value |= group << (7 * group_index)
    return value


def _read_encoder(index):
    payload = _read_payload(_encoder_requests[index], 13)
    if payload is None or payload[0] != index:
        return None
    angle = _unpack_u32(payload[1:])
    if angle is None:
        return None
    return angle - (1 << 32) if angle & (1 << 31) else angle


def read_encoders():
    """Read raw angles in degrees and stamp receipt after both wheel queries."""
    left = _read_encoder(0)
    right = _read_encoder(1)
    return time.ticks_ms(), left, right


def _read_range():
    """Return receipt ticks with distance in millimetres, or None without a valid echo."""
    payload = _read_payload(_range_request, 12)
    ticks = time.ticks_ms()
    bits = _unpack_u32(payload) if payload is not None else None
    if bits is None:
        return ticks, None
    cm, = struct.unpack("<f", struct.pack("<I", bits))
    return ticks, min(2999, round(cm * 10)) if 3 <= cm < 300 else None


read_range = _read_range if _range_request is not None else None
