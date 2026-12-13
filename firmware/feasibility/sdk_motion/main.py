"""Link motion fixture for a disposable ESP32 QEMU guest."""

import struct

from link import Device, HELLO, MAINTENANCE, PING, REPLY, encode
from link_runtime import serve
from motion_wire import ACK, ARM, CAPABILITY, DRIVE, DRIVE_FORMAT, MAX_LIFETIME_MS, REFUSED, STOP
from native_timer_latch import arm_velocity, hold, stop


class MotionDevice(Device):
    def __init__(self, *sources):
        super().__init__(*sources)
        self._disarm()

    def _disarm(self):
        self._armed = False
        stop()

    def _capabilities(self):
        return super()._capabilities() | CAPABILITY

    def _additional_reply(self, operation, sequence, payload):
        if operation == STOP:
            if payload:
                return REFUSED
            self._disarm()
            return ACK
        if operation == ARM:
            if payload:
                return REFUSED
            self._armed = True
            return ACK
        if operation == DRIVE:
            if not self._armed or len(payload) != struct.calcsize(DRIVE_FORMAT):
                return REFUSED
            linear, angular, duration = struct.unpack(DRIVE_FORMAT, payload)
            return ACK if arm_velocity(sequence, duration, linear, angular) else REFUSED
        return None

    def reply(self, request):
        response = super().reply(request)
        if response is None:
            return None
        operation, session, sequence, payload = request
        if operation in (HELLO, MAINTENANCE):
            self._disarm()
        elif operation == PING and len(payload) == 3 and payload.startswith(b"H"):
            hold_ms, = struct.unpack("<H", payload[1:])
            if 1 <= hold_ms <= MAX_LIFETIME_MS:
                snapshot = struct.pack("<QQIIII", *hold(hold_ms))
                return encode(PING | REPLY, session, sequence, snapshot)
        return response


try:
    serve(MotionDevice)
finally:
    stop()
