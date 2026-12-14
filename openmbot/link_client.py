"""Synchronous host client for the OpenMBot Link protocol."""

from math import isfinite, radians
import secrets
import struct
from time import monotonic

from . import link


_ENCODER_STATE = struct.Struct("<IBii")
_IMU_HEADER = struct.Struct("<BBQI")
_IMU_STATUS = ("unavailable", "fresh", "stale")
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

    def imu_state(self):
        """Read the opt-in IMU snapshot on its firmware monotonic clock."""
        if not self.capabilities & link.IMU_STATE:
            raise NotImplementedError("Native Link peer lacks IMU support")
        payload = self.request(link.READ_STATE, bytes((link.IMU_STATE,)))
        if len(payload) != _IMU_HEADER.size + 18:
            raise ValueError("invalid IMU state length")
        profile, validity, receipt_us, sequence = _IMU_HEADER.unpack_from(payload)
        if profile != 1 or validity >= len(_IMU_STATUS):
            raise ValueError("invalid IMU state profile or validity")
        status = _IMU_STATUS[validity]
        if (status == "unavailable") != (receipt_us == 0) or (not receipt_us and sequence):
            raise ValueError("invalid IMU state timestamp or sequence")
        packed = payload[_IMU_HEADER.size:]
        acceleration = gyro = None
        if status == "fresh":
            values = tuple(int.from_bytes(packed[offset:offset + 3], "little", signed=True) / 100000
                           for offset in range(0, len(packed), 3))
            acceleration, gyro = values[:3], values[3:]
        elif any(packed):
            raise ValueError("invalid IMU vectors for an expired or unavailable sample")
        return {"source": "mpu6887", "frame": "sensor", "calibration": "emulated_nominal",
                "acceleration_mps2": acceleration, "gyro_rad_s": gyro, "receipt_us": receipt_us,
                "sequence": sequence, "status": status}

    def ping(self, payload):
        if self.request(link.PING, payload) != payload:
            raise ValueError("unexpected PING echo")
