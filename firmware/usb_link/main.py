"""Standalone USB Link witness for the disposable CyberPi QEMU image."""

import gc
import micropython
import select
import sys
import time

from link import Decoder, Device, MAINTENANCE, STARTUP_DELIMITERS

try:
    import link_shield
except ImportError:
    read_battery = None
    read_encoders = None
    read_range = None
else:
    read_battery = link_shield.read_battery
    read_encoders = link_shield.read_encoders
    read_range = getattr(link_shield, "read_range", None)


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
