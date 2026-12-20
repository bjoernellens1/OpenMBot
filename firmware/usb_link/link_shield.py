"""Read-only mBuild providers for the OpenMBot QEMU UART2 fixture."""

import struct
import time

from machine import UART


_START = 0xF0
_END = 0xF7
_TIMEOUT_MS = 80
_RX_BUDGET = 256
_RX_CHUNK = 32

# These frames are the read-only requests used by the OpenMBot QEMU peer.
_BATTERY_REQUEST = b"\xf0\x01\x67\x07\x71\x60\xf7"  # power_get_battery_voltage
_ENCODER_REQUESTS = (b"\xf0\x01\x67\x07\x1a\x01\x0a\xf7", b"\xf0\x01\x67\x07\x1a\x02\x0b\xf7")
_RANGE_REQUEST = b"\xf0\x01\x63\x0f\x01\x74\xf7"
_bus = UART(2, baudrate=115200, timeout=2, timeout_char=2)


def _read_payload(request, payload_size, reply_index=None):
    try:
        drain = _RX_BUDGET
        while waiting := _bus.any():
            if not drain:
                # A continuously busy bus cannot be resynchronized here.
                return None
            data = _bus.read(min(waiting, _RX_CHUNK, drain))
            if not data:
                return None
            drain -= len(data)
        if _bus.write(request) == len(request):
            return _read_reply(request[1:5], payload_size, reply_index)
    except OSError:
        return None


def _read_reply(header, payload_size, reply_index):
    start = time.ticks_ms()
    body_size = len(header) + payload_size + 1
    body = None
    budget = _RX_BUDGET
    while budget and time.ticks_diff(time.ticks_ms(), start) < _TIMEOUT_MS:
        data = _bus.read(min(_RX_CHUNK, budget, max(1, _bus.any())))
        if not data:
            continue
        if time.ticks_diff(time.ticks_ms(), start) >= _TIMEOUT_MS:
            return None
        budget -= len(data)
        for value in data:
            if value == _START:
                body = bytearray()
            elif body is not None:
                if value == _END:
                    if (len(body) == body_size
                            and body[:len(header)] == header
                            and (reply_index is None or body[len(header)] == reply_index)
                            and body[-1] == (sum(body[:-1]) & 0x7F)):
                        return body[len(header):-1]
                    body = None
                elif value > 0x7F or len(body) == body_size:
                    body = None
                else:
                    body.append(value)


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
    payload = _read_payload(_ENCODER_REQUESTS[index], 6, index)
    if payload is None:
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


def read_range():
    """Return receipt ticks with distance in millimetres, or None without a valid echo."""
    payload = _read_payload(_RANGE_REQUEST, 5)
    ticks = time.ticks_ms()
    bits = _unpack_u32(payload) if payload is not None else None
    if bits is None:
        return ticks, None
    cm, = struct.unpack("<f", struct.pack("<I", bits))
    return ticks, min(2999, round(cm * 10)) if 3 <= cm < 300 else None


def read_battery():
    """Return receipt ticks with a percentage derived from the pack voltage, or None.

    The shield reports volts as a seven-bit binary32; 3.3 V maps to 0% and 4.2 V to 100%.
    """
    payload = _read_payload(_BATTERY_REQUEST, 5)
    ticks = time.ticks_ms()
    bits = _unpack_u32(payload) if payload is not None else None
    if bits is None:
        return ticks, None
    volts, = struct.unpack("<f", struct.pack("<I", bits))
    if not 2.0 <= volts <= 5.5:
        return ticks, None
    millivolts = round(volts * 1000)
    return ticks, max(0, min(100, (millivolts - 3300 + 4) // 9))
