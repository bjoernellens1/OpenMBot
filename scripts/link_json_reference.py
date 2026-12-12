"""Bounded newline-delimited JSON for the Link framing benchmark only."""

import binascii
import json


_MAX_LINE = 96
_MAX_PAYLOAD = 32


def _base64(data):
    return binascii.b2a_base64(data).rstrip().decode("ascii")


def encode(operation, session, sequence, payload=b""):
    message = [1, operation, _base64(session), sequence, _base64(payload)]
    body = json.dumps(message, separators=(",", ":")).encode("ascii")
    return body[:-1] + b"," + str(binascii.crc32(body)).encode("ascii") + b"]\n"


def _decode(line):
    try:
        version, operation, token, sequence, message, checksum = json.loads(line.decode("ascii"))
        start = line.rfind(b",")
        if checksum != binascii.crc32(line[:start] + b"]"):
            return None
        if version != 1 or type(operation) is not int or not 0 <= operation <= 255:
            return None
        if type(sequence) is not int or not 0 <= sequence <= 0xFFFFFFFF:
            return None
        session = binascii.a2b_base64(token.encode("ascii"))
        payload = binascii.a2b_base64(message.encode("ascii"))
        if len(session) != 8 or len(payload) > _MAX_PAYLOAD:
            return None
        if _base64(session) != token or _base64(payload) != message:
            return None
    except (AttributeError, TypeError, ValueError):
        return None
    return operation, session, sequence, payload


class Decoder:
    def __init__(self):
        self._line = bytearray()
        self._overflow = False

    def push(self, value):
        if value == 10:
            line, overflow = self._line, self._overflow
            self._line = bytearray()
            self._overflow = False
            if line and not overflow:
                return _decode(line)
        elif not self._overflow:
            if len(self._line) == _MAX_LINE:
                self._overflow = True
            else:
                self._line.append(value)
        return None
