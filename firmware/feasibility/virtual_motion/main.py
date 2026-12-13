"""QEMU-only Link fixture that exercises an in-memory command deadline."""

import micropython
import select
import struct
import sys

from link import Decoder, Device, HELLO, MAINTENANCE, PING, REPLY, STARTUP_DELIMITERS, encode
from native_timer_latch import arm, hold, state, stop


def serve():
    decoder = Decoder()
    device = Device(sys.implementation.version[:3], state)
    source = sys.stdin.buffer
    sink = sys.stdout.buffer
    poller = select.poll()
    poller.register(source, select.POLLIN)
    armed = False
    micropython.kbd_intr(-1)
    try:
        stop()
        sink.write(STARTUP_DELIMITERS)
        while True:
            events = poller.poll(25)
            if not events or not events[0][1] & select.POLLIN:
                continue
            data = source.read(1)
            if not data:
                continue
            request = decoder.push(data[0])
            if request is None:
                continue
            reply = device.reply(request)
            if reply is None:
                continue

            operation, session, sequence, payload = request
            if operation in (HELLO, MAINTENANCE):
                stop()
                armed = False
            elif operation == PING:
                if payload == b"A":
                    armed = True
                elif payload == b"X":
                    stop()
                    armed = False
                elif len(payload) == 3:
                    duration_ms = int.from_bytes(payload[1:], "little")
                    if 1 <= duration_ms <= 500:
                        if payload[:1] == b"D" and armed:
                            arm(sequence, duration_ms)
                        elif payload[:1] == b"H":
                            snapshot = struct.pack("<QQIIII", *hold(duration_ms))
                            reply = encode(PING | REPLY, session, sequence, snapshot)

            sink.write(reply)
            if operation == MAINTENANCE:
                return
    finally:
        try:
            stop()
        finally:
            micropython.kbd_intr(3)


serve()
