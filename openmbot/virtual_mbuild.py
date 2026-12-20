"""Read-only mBuild peers for firmware emulation."""

import math
import struct

from .sim import Robot


_START = 0xF0
_END = 0xF7
_SHIELD_ADDRESS = b"\x01\x67\x07"
_BATTERY_VOLTAGE = 0x71
_ENCODER_POSITION = 0x1A
_SONAR_DISTANCE = b"\x01\x63\x0f\x01"
_MAX_REQUEST_BODY = 6  # Address, command, optional port and checksum.


def _pack_7bit_u32(value: int) -> bytes:
    return bytes((value >> shift) & 0x7F for shift in range(0, 32, 7))


class StarterShield:
    """Translate UART requests to battery and encoder replies from a virtual robot."""

    def __init__(self, robot: Robot, *, battery_percent: int = 48, encoder_offset_deg: int = 0):
        if type(battery_percent) is not int or not 0 <= battery_percent <= 100:
            raise ValueError("battery percent must be an integer from 0 to 100")
        if type(encoder_offset_deg) is not int:
            raise ValueError("encoder offset must be an integer")
        self._robot = robot
        self._battery_percent = battery_percent
        self._encoder_offset_deg = encoder_offset_deg
        self._request: bytearray | None = None

    def feed(self, data: bytes) -> bytes:
        """Consume any chunk of the UART stream and return all completed replies."""
        replies = bytearray()
        for value in data:
            if value == _START:
                self._request = bytearray()
            elif self._request is not None:
                if value == _END:
                    replies.extend(self._reply(bytes(self._request)))
                    self._request = None
                elif value & 0x80 or len(self._request) >= _MAX_REQUEST_BODY:
                    self._request = None
                else:
                    self._request.append(value)
        return bytes(replies)

    def _reply(self, body: bytes) -> bytes:
        if len(body) < 5 or body[-1] != (sum(body[:-1]) & 0x7F):
            return b""
        payload = self._reply_payload(body[:4], body[4:-1])
        if not payload:
            return b""
        return bytes((_START, *payload, sum(payload) & 0x7F, _END))

    def _reply_payload(self, header: bytes, arguments: bytes) -> bytes:
        if header[:3] != _SHIELD_ADDRESS:
            return b""
        command = header[-1]
        if command == _BATTERY_VOLTAGE and not arguments:
            # Linear model of the cell: 3.3 V = 0%, 4.2 V = 100%, sent as a binary32.
            volts = (3300 + 9 * self._battery_percent) / 1000
            bits = int.from_bytes(struct.pack("<f", volts), "little")
            return header + _pack_7bit_u32(bits)
        if command == _ENCODER_POSITION and arguments in (b"\x01", b"\x02"):
            index = arguments[0] - 1
            state = self._robot.read()
            angle = (state.left_encoder_rad, state.right_encoder_rad)[index]
            wheel_degrees = (round(math.degrees(angle)) + self._encoder_offset_deg) & 0xFFFFFFFF
            return header + bytes((index,)) + _pack_7bit_u32(wheel_degrees)
        return b""


class Mbot2Peer(StarterShield):
    """Model the starter shield and the fixture-addressed ultrasonic sensor."""

    def _reply_payload(self, header: bytes, arguments: bytes) -> bytes:
        if header == _SONAR_DISTANCE and not arguments:
            distance_m = self._robot.read().range_m
            # The sensor's reported 300 cm limit also represents no in-range echo.
            centimeters = 300.0 if distance_m is None or distance_m >= 3.0 else distance_m * 100
            bits = int.from_bytes(struct.pack("<f", centimeters), "little")
            return header + _pack_7bit_u32(bits)
        return super()._reply_payload(header, arguments)
