"""Optional read-only battery provider for a locally built CyberPi CONTROL image."""

import time

from makeblock.mbuild import engine, frame
from makeblock.mbuild.transport import UARTTransport


_bus = UARTTransport(timeout=80)
_request = engine.Device(0x6707, block=1).encode("power_get_battery_level")
_reply_prefix = _request[1:-2]


def read_battery():
    """Return receipt ticks with a percentage, or None when no valid reply arrives."""
    try:
        waiting = _bus.uart.any()
        if waiting:
            _bus.read(waiting)
        if _bus.write(_request) != len(_request):
            return time.ticks_ms(), None
        data = _bus.read(8)
    except OSError:
        return time.ticks_ms(), None
    ticks = time.ticks_ms()
    for payload in frame.FrameParser().feed(data):
        if len(payload) == 5 and payload[:4] == _reply_prefix and payload[4] <= 100:
            return ticks, payload[4]
    return ticks, None
