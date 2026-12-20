"""Bounded read-only OpenMBot Link framing shared by Python and MicroPython."""

import binascii
import os
import struct


VERSION = 1
HELLO = 1
PING = 2
STATUS = 3
MAINTENANCE = 4
READ_STATE = 5
REBOOT = 9  # TCP only; ACK/REFUSED byte like ARM, restart ~200 ms after the ACK
CLOCK = 10  # empty request; reply u64 rx_us, u64 tx_us on the device esp_timer clock (docs/TIMING.md)
STAMPED_CAPABILITY = 0x10  # HELLO capability bit: CLOCK op and stamped READ_STATE selectors
STAMPED = 0x80  # READ_STATE selector flag: legacy reply followed by u64 acquisition stamps (us)
BATTERY_STATE = 0x01
ENCODER_STATE = 0x02
RANGE_STATE = 0x04
FLAGS_STATE = 0x08  # READ_STATE selector: flags byte + u16 maintenance auto-exit seconds
FLAG_MAINTENANCE = 1
FLAG_ARMED = 2
FLAG_DRIVING = 4
REPLY = 0x80
NO_SESSION = bytes(8)
MAX_PAYLOAD = 32
STARTUP_DELIMITERS = bytes(4)

_HEADER = "<BB8sI"
_HEADER_SIZE = struct.calcsize(_HEADER)
_CRC_SIZE = 4
_MAX_ENCODED = _HEADER_SIZE + MAX_PAYLOAD + _CRC_SIZE + 1
_ENCODER_SELECTOR = bytes((ENCODER_STATE,))
_RANGE_SELECTOR = bytes((RANGE_STATE,))
_BATTERY_STAMPED = bytes((BATTERY_STATE | STAMPED,))
_ENCODER_STAMPED = bytes((ENCODER_STATE | STAMPED,))
_RANGE_STAMPED = bytes((RANGE_STATE | STAMPED,))


def _valid_angle(angle):
    return type(angle) is int and -(1 << 31) <= angle < (1 << 31)


def encode(operation, session, sequence, payload=b""):
    """Encode a frame with leading and trailing zero delimiters."""
    if len(session) != len(NO_SESSION) or len(payload) > MAX_PAYLOAD:
        raise ValueError("invalid session or payload length")
    frame = struct.pack(_HEADER, VERSION, operation, session, sequence) + payload
    raw = frame + struct.pack("<I", binascii.crc32(frame))
    # Frames are shorter than 254 bytes, so each COBS block ends at a zero or EOF.
    cobs = b"".join(bytes((len(part) + 1,)) + part for part in raw.split(b"\0"))
    return b"\0" + cobs + b"\0"


def _decode(encoded):
    raw = bytearray()
    offset = 0
    while offset < len(encoded):
        end = offset + encoded[offset]
        if end > len(encoded):
            return None
        raw.extend(encoded[offset + 1:end])
        if end < len(encoded):
            raw.append(0)
        offset = end
    if len(raw) < _HEADER_SIZE + _CRC_SIZE:
        return None
    frame = raw[:-_CRC_SIZE]
    checksum, = struct.unpack("<I", raw[-_CRC_SIZE:])
    if frame[0] != VERSION or checksum != binascii.crc32(frame):
        return None
    _, operation, session, sequence = struct.unpack(_HEADER, frame[:_HEADER_SIZE])
    return operation, session, sequence, bytes(frame[_HEADER_SIZE:])


class Decoder:
    """Read one byte at a time and discard invalid packets at the next delimiter."""

    def __init__(self):
        self._packet = bytearray()
        self._overflow = False

    def push(self, value):
        if value == 0:
            packet, overflow = self._packet, self._overflow
            self._packet = bytearray()
            self._overflow = False
            if packet and not overflow:
                return _decode(packet)
        elif not self._overflow:
            if len(self._packet) == _MAX_ENCODED:
                self._overflow = True
            else:
                self._packet.append(value)
        return None


class Device:
    """Serve one session of read-only operations without keeping a request queue."""

    def __init__(self, firmware_version, read_status, read_battery=None, read_encoders=None, read_range=None,
                 read_clock=None, read_stamps=None):
        """read_clock() -> (rx_us, tx_us) enables CLOCK; read_stamps(selector) -> tuple of u64 acquisition
        stamps enables the stamped READ_STATE selectors (battery 1, encoders 2 (left, right), range 1)."""
        self._read_clock = read_clock
        self._read_stamps = read_stamps
        self._firmware_version = bytes(firmware_version)
        self._read_status = read_status
        self._read_battery = read_battery
        self._read_encoders = read_encoders
        self._read_range = read_range
        self._session = NO_SESSION
        self._sequence = 0

    def _capabilities(self):
        capabilities = 0
        if self._read_battery is not None:
            capabilities |= BATTERY_STATE
        if self._read_encoders is not None:
            capabilities |= ENCODER_STATE
        if self._read_range is not None:
            capabilities |= RANGE_STATE
        if self._read_clock is not None or self._read_stamps is not None:
            capabilities |= STAMPED_CAPABILITY
        return capabilities

    def _additional_reply(self, operation, sequence, payload):
        return None

    def reply(self, request):
        operation, session, sequence, payload = request
        if operation == HELLO:
            if session != NO_SESSION or payload:
                return None
            self._session = os.urandom(len(NO_SESSION))
            if self._session == NO_SESSION:
                return None
            self._sequence = 0
            body = self._firmware_version
            capabilities = self._capabilities()
            if capabilities:
                body += bytes((capabilities,))
            return encode(HELLO | REPLY, self._session, sequence, body)

        if session == NO_SESSION or session != self._session or sequence <= self._sequence:
            return None
        if operation == PING:
            body = payload
        elif operation == STATUS and not payload:
            body = struct.pack("<II", *self._read_status())
        elif operation == READ_STATE and not payload and self._read_battery is not None:
            ticks, percent = self._read_battery()
            valid = type(percent) is int and 0 <= percent <= 100
            body = struct.pack("<IBB", ticks, valid, percent if valid else 0)
        elif operation == READ_STATE and payload == _ENCODER_SELECTOR and self._read_encoders is not None:
            ticks, left, right = self._read_encoders()
            left_valid, right_valid = _valid_angle(left), _valid_angle(right)
            mask = left_valid | (right_valid << 1)
            body = struct.pack("<IBii", ticks, mask, left if left_valid else 0, right if right_valid else 0)
        elif operation == READ_STATE and payload == _RANGE_SELECTOR and self._read_range is not None:
            ticks, range_mm = self._read_range()
            valid = type(range_mm) is int and 30 <= range_mm < 3000
            body = struct.pack("<IBH", ticks, valid, range_mm if valid else 0)
        elif operation == CLOCK and not payload and self._read_clock is not None:
            body = struct.pack("<QQ", *self._read_clock())
        elif (operation == READ_STATE and self._read_stamps is not None
              and payload in (_BATTERY_STAMPED, _ENCODER_STAMPED, _RANGE_STAMPED)):
            selector = payload[0] & ~STAMPED
            if selector == BATTERY_STATE and self._read_battery is not None:
                ticks, percent = self._read_battery()
                valid = type(percent) is int and 0 <= percent <= 100
                body = struct.pack("<IBB", ticks, valid, percent if valid else 0)
            elif selector == ENCODER_STATE and self._read_encoders is not None:
                ticks, left, right = self._read_encoders()
                left_valid, right_valid = _valid_angle(left), _valid_angle(right)
                body = struct.pack("<IBii", ticks, left_valid | (right_valid << 1),
                                   left if left_valid else 0, right if right_valid else 0)
            elif selector == RANGE_STATE and self._read_range is not None:
                ticks, range_mm = self._read_range()
                valid = type(range_mm) is int and 30 <= range_mm < 3000
                body = struct.pack("<IBH", ticks, valid, range_mm if valid else 0)
            else:
                return None
            body += struct.pack("<%dQ" % (2 if selector == ENCODER_STATE else 1), *self._read_stamps(selector))
        elif operation == MAINTENANCE and not payload:
            body = b""
            self._session = NO_SESSION
        else:
            body = self._additional_reply(operation, sequence, payload)
            if body is None:
                return None
        self._sequence = sequence
        return encode(operation | REPLY, session, sequence, body)
