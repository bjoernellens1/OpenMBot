"""Read-only mBuild starter-shield peer for firmware emulation."""

import math

from .sim import Robot


_START = 0xF0
_END = 0xF7
_SHIELD_ADDRESS = b"\x01\x67\x07"
_BATTERY_LEVEL = 0x79
_ENCODER_POSITION = 0x1A
_MAX_REQUEST_BODY = 6  # Address, command, optional port and checksum.


class StarterShield:
    """Translate UART requests to battery and encoder replies from a virtual robot."""

    def __init__(self, robot: Robot, *, battery_percent: int = 48):
        if type(battery_percent) is not int or not 0 <= battery_percent <= 100:
            raise ValueError("battery percent must be an integer from 0 to 100")
        self._robot = robot
        self._battery_percent = battery_percent
        self._request: bytearray | None = None

    def feed(self, data: bytes) -> bytes:
        """Consume any chunk of the UART stream and return all completed replies."""
        replies = bytearray()
        for value in data:
            if value == _START:
                self._request = bytearray()
            elif self._request is not None:
                if value == _END:
                    replies.extend(self._reply(self._request))
                    self._request = None
                elif value & 0x80 or len(self._request) >= _MAX_REQUEST_BODY:
                    self._request = None
                else:
                    self._request.append(value)
        return bytes(replies)

    def _reply(self, body: bytearray) -> bytes:
        if len(body) < 5 or body[-1] != (sum(body[:-1]) & 0x7F):
            return b""
        if body[:3] != _SHIELD_ADDRESS:
            return b""

        header, arguments = body[:4], body[4:-1]
        command = header[-1]
        if command == _BATTERY_LEVEL and not arguments:
            payload = header + bytes((self._battery_percent,))
        elif command == _ENCODER_POSITION and arguments in (b"\x01", b"\x02"):
            index = arguments[0] - 1
            state = self._robot.read()
            angle = (state.left_encoder_rad, state.right_encoder_rad)[index]
            wheel_degrees = round(math.degrees(angle)) & 0xFFFFFFFF
            position = bytes((wheel_degrees >> shift) & 0x7F for shift in range(0, 32, 7))
            payload = header + bytes((index,)) + position
        else:
            return b""

        return bytes((_START, *payload, sum(payload) & 0x7F, _END))
