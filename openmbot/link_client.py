"""Synchronous host client for the OpenMBot Link protocol."""

from math import isfinite, radians
import secrets
import struct
from time import monotonic

from . import link


_ENCODER_STATE = struct.Struct("<IBii")
_RANGE_STATE = struct.Struct("<IBH")


class LinkClient:
    """Exchange one Link request at a time over a socket-like connection."""

    def __init__(self, wire, *, timeout_s=10.0):
        if not isfinite(timeout_s) or timeout_s <= 0:
            raise ValueError("Link timeout must be finite and positive")
        self._timeout_s = timeout_s
        self.wire = wire
        self.pending = bytearray()
        self.decoder = link.Decoder()
        self.session = link.NO_SESSION
        self.sequence = 0
        self.discarded_before_hello = 0
        self.capabilities = 0

    @staticmethod
    def _remaining(deadline):
        remaining = deadline - monotonic()
        if remaining <= 0:
            raise TimeoutError("Link deadline expired")
        return remaining

    def _read(self, deadline):
        self.wire.settimeout(self._remaining(deadline))
        data = self.wire.recv(256)
        if not data:
            raise ConnectionError("Link transport closed")
        self._remaining(deadline)
        return data

    def wait_for(self, marker):
        deadline = monotonic() + self._timeout_s
        output = bytearray(self.pending)
        self.pending.clear()
        while marker not in output:
            output.extend(self._read(deadline))
        end = output.index(marker) + len(marker)
        self.pending.extend(output[end:])
        return bytes(output[:end])

    def _receive_frame(self, deadline):
        while True:
            for index, value in enumerate(self.pending):
                frame = self.decoder.push(value)
                if frame is not None:
                    del self.pending[:index + 1]
                    return frame
            self.pending[:] = self._read(deadline)

    def _exchange(self, operation, session, sequence, payload=b"", *, resync=False):
        deadline = monotonic() + self._timeout_s
        frame = link.encode(operation, session, sequence, payload)
        self.wire.settimeout(self._remaining(deadline))
        self.wire.sendall(frame)
        while True:
            self._remaining(deadline)
            reply, token, correlated, value = self._receive_frame(deadline)
            if (reply, correlated) == (operation | link.REPLY, sequence):
                break
            if not resync:
                raise ValueError("unexpected reply operation or sequence")
            self.discarded_before_hello += 1
        if operation != link.HELLO and token != session:
            raise ValueError("unexpected reply session")
        return token, value

    def hello(self, *, resync=False):
        token, version = self._exchange(link.HELLO, link.NO_SESSION, secrets.randbits(32), resync=resync)
        if token in (link.NO_SESSION, self.session) or len(version) not in (3, 4):
            raise ValueError("invalid HELLO session or version")
        self.session, self.sequence = token, 0
        self.capabilities = version[3] if len(version) == 4 else 0
        return ".".join(map(str, version[:3]))

    def request(self, operation, payload=b""):
        self.sequence += 1
        _, value = self._exchange(operation, self.session, self.sequence, payload)
        return value

    def status(self):
        ticks, heap = struct.unpack("<II", self.request(link.STATUS))
        return {"ticks_ms": ticks, "gc_free_bytes": heap}

    def battery_state(self):
        ticks, valid, percent = struct.unpack("<IBB", self.request(link.READ_STATE))
        if valid not in (0, 1) or percent > 100 or (not valid and percent):
            raise ValueError("invalid battery state payload")
        return {"ticks_ms": ticks, "battery_percent": percent if valid else None}

    def encoder_state(self):
        value = self.request(link.READ_STATE, bytes((link.ENCODER_STATE,)))
        if len(value) != _ENCODER_STATE.size:
            raise ValueError("invalid encoder state length")
        ticks, valid, left, right = _ENCODER_STATE.unpack(value)
        if valid & ~3 or (left and not (valid & 1)) or (right and not (valid & 2)):
            raise ValueError("invalid encoder state payload")
        return {
            "ticks_ms": ticks,
            "left_encoder_rad": radians(left) if valid & 1 else None,
            "right_encoder_rad": radians(right) if valid & 2 else None,
        }

    def range_state(self):
        value = self.request(link.READ_STATE, bytes((link.RANGE_STATE,)))
        if len(value) != _RANGE_STATE.size:
            raise ValueError("invalid range state length")
        ticks, valid, millimetres = _RANGE_STATE.unpack(value)
        if valid not in (0, 1) or (valid and not 30 <= millimetres < 3000) or (not valid and millimetres):
            raise ValueError("invalid range state payload")
        return {"ticks_ms": ticks, "range_m": millimetres / 1000 if valid else None}

    def clock(self):
        """One CLOCK exchange: device receive and transmit times (esp_timer us)."""
        value = self.request(link.CLOCK)
        if len(value) != 16:
            raise ValueError("invalid clock reply length")
        return struct.unpack("<QQ", value)

    def _stamped(self, selector, fmt):
        value = self.request(link.READ_STATE, bytes((selector | link.STAMPED,)))
        if len(value) != struct.calcsize(fmt):
            raise ValueError("invalid stamped state length")
        return struct.unpack(fmt, value)

    def battery_state_stamped(self):
        ticks, valid, percent, stamp = self._stamped(link.BATTERY_STATE, "<IBBQ")
        if valid not in (0, 1) or percent > 100 or (not valid and percent):
            raise ValueError("invalid battery state payload")
        return {"ticks_ms": ticks, "battery_percent": percent if valid else None,
                "device_time_us": stamp if valid else None}

    def encoder_state_stamped(self):
        ticks, valid, left, right, left_us, right_us = self._stamped(link.ENCODER_STATE, "<IBiiQQ")
        if valid & ~3 or (left and not (valid & 1)) or (right and not (valid & 2)):
            raise ValueError("invalid encoder state payload")
        return {
            "ticks_ms": ticks,
            "left_encoder_rad": radians(left) if valid & 1 else None,
            "right_encoder_rad": radians(right) if valid & 2 else None,
            "left_device_time_us": left_us if valid & 1 else None,
            "right_device_time_us": right_us if valid & 2 else None,
        }

    def range_state_stamped(self):
        ticks, valid, millimetres, stamp = self._stamped(link.RANGE_STATE, "<IBHQ")
        if valid not in (0, 1) or (valid and not 30 <= millimetres < 3000) or (not valid and millimetres):
            raise ValueError("invalid range state payload")
        return {"ticks_ms": ticks, "range_m": millimetres / 1000 if valid else None,
                "device_time_us": stamp if valid else None}

    def flags_state(self):
        value = self.request(link.READ_STATE, bytes((link.FLAGS_STATE,)))
        if len(value) not in (3, 20):
            raise ValueError("invalid flags state length")
        flags, remaining = value[0], value[1] | value[2] << 8
        if flags & ~7:
            raise ValueError("invalid flags state payload")
        return {
            "maintenance": bool(flags & link.FLAG_MAINTENANCE),
            "armed": bool(flags & link.FLAG_ARMED),
            "driving": bool(flags & link.FLAG_DRIVING),
            "maintenance_idle_s": remaining,
            **({"stop_reason": value[3], "stop_counts": tuple(value[4:20])} if len(value) == 20 else {}),
        }

    def reboot(self):
        """Request a restart; True if the robot accepted (it was disarmed)."""
        value = self.request(link.REBOOT)
        if value not in (b"\x00", b"\x01"):
            raise ValueError("invalid reboot reply")
        return value == b"\x01"

    def ping(self, payload):
        if self.request(link.PING, payload) != payload:
            raise ValueError("unexpected PING echo")
