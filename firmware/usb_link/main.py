"""Standalone USB Link witness for the disposable CyberPi QEMU image."""

import gc
import micropython
import select
import sys
import time

from link import Decoder, Device, MAINTENANCE, STARTUP_DELIMITERS

try:
    import native_core
except ImportError:
    try:
        import link_shield
    except ImportError:
        read_battery = read_encoders = read_range = None
    else:
        read_battery = link_shield.read_battery
        read_encoders = link_shield.read_encoders
        read_range = getattr(link_shield, "read_range", None)
else:
    _TICKS_MASK = time.ticks_add(0, -1)

    # Preserve the Link receipt clock and integer percent wire representation.
    def read_battery():
        permille, receipt_us, _, _ = native_core.battery()
        if permille is None:
            return time.ticks_ms(), None
        return (receipt_us // 1000) & _TICKS_MASK, permille // 10

    def read_encoders():
        left, right = native_core.encoders()
        receipt_us = max(left[1] or 0, right[1] or 0)
        ticks = ((receipt_us // 1000) & _TICKS_MASK) if receipt_us else time.ticks_ms()
        return ticks, left[4], right[4]

    def read_range():
        _, receipt_us, _, _, mm = native_core.sonar()
        ticks = ((receipt_us // 1000) & _TICKS_MASK) if receipt_us is not None else time.ticks_ms()
        return ticks, mm


def read_status():
    return time.ticks_ms(), gc.mem_free()


def serve(device_type=Device):
    decoder = Decoder()
    device = device_type(
        sys.implementation.version[:3], read_status, read_battery, read_encoders, read_range,
    )
    source = sys.stdin.buffer
    sink = sys.stdout.buffer
    poller = select.poll()
    poller.register(source, select.POLLIN)
    micropython.kbd_intr(-1)
    try:
        sink.write(STARTUP_DELIMITERS)
        while True:
            events = poller.poll(25)
            if not events or not events[0][1] & select.POLLIN:
                continue
            received = source.read(1)
            if not received:
                continue
            request = decoder.push(received[0])
            if request is None:
                continue
            reply = device.reply(request)
            if reply is not None:
                sink.write(reply)
                if request[0] == MAINTENANCE:
                    return
    finally:
        micropython.kbd_intr(3)


if __name__ == "__main__":
    serve()
