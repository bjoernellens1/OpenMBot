"""Authenticated OpenMBot Link records over TCP (see docs/LINK-TCP.md). LAN only; not encrypted."""

import hashlib
import hmac
import os
import struct

MAGIC = b"OMBT1"
CLIENT_TO_SERVER = 1
SERVER_TO_CLIENT = 2
TAG_SIZE = 8
MAX_PAYLOAD = 250
HANDSHAKE_TIMEOUT_S = 2.0
_LABEL = b"OpenMBot Link TCP v1 "


def _mac(key, *parts):
    return hmac.new(key, b"".join(parts), hashlib.sha256).digest()


def _recv_exact(sock, size):
    data = bytearray()
    while len(data) < size:
        chunk = sock.recv(size - len(data))
        if not chunk:
            raise ConnectionError("Link TCP peer closed during handshake")
        data.extend(chunk)
    return bytes(data)


def client_handshake(sock, key, *, timeout_s=HANDSHAKE_TIMEOUT_S):
    """Authenticate both sides and return the 32-byte session key."""
    if not isinstance(key, (bytes, bytearray)) or len(key) != 32:
        raise ValueError("Link key must be 32 bytes")
    key = bytes(key)
    sock.settimeout(timeout_s)
    hello = _recv_exact(sock, len(MAGIC) + 16)
    if hello[:len(MAGIC)] != MAGIC:
        raise ConnectionError("Link TCP server sent a bad greeting")
    server_nonce = hello[len(MAGIC):]
    client_nonce = os.urandom(16)
    sock.sendall(client_nonce + _mac(key, _LABEL + b"client", server_nonce, client_nonce))
    proof = _recv_exact(sock, 32)
    if not hmac.compare_digest(proof, _mac(key, _LABEL + b"server", client_nonce, server_nonce)):
        raise ConnectionError("Link TCP server failed authentication")
    return _mac(key, _LABEL + b"session", server_nonce, client_nonce)


def encode_record(session_key, direction, counter, frame):
    """Build one record from a COBS frame without its trailing 0x00 delimiter."""
    if not 1 <= len(frame) <= MAX_PAYLOAD:
        raise ValueError("Link record payload must be 1..250 bytes")
    if not 0 <= counter < 1 << 32:
        raise ConnectionError("Link record counter exhausted")
    head = bytes((len(frame),))
    tag = _mac(session_key, bytes((direction,)), struct.pack("<I", counter), head, frame)[:TAG_SIZE]
    return head + frame + tag


def decode_record(session_key, direction, counter, record):
    """Verify one complete record and return its frame; raise ConnectionError if invalid."""
    if not 0 <= counter < 1 << 32:
        raise ConnectionError("Link record counter exhausted")
    length = record[0] if record else 0
    if not 1 <= length <= MAX_PAYLOAD or len(record) != 1 + length + TAG_SIZE:
        raise ConnectionError("Invalid Link record length")
    frame = bytes(record[1:1 + length])
    expected = _mac(session_key, bytes((direction,)), struct.pack("<I", counter), record[:1], frame)[:TAG_SIZE]
    if not hmac.compare_digest(bytes(record[1 + length:]), expected):
        raise ConnectionError("Invalid Link record tag")
    return frame


class AuthWire:
    """Socket-like wire carrying delimiter-terminated Link frames as authenticated records."""

    def __init__(self, sock, session_key):
        self._sock = sock
        self._key = session_key
        self._send_counter = 0
        self._recv_counter = 0
        self._raw = bytearray()
        self._out = bytearray()

    def settimeout(self, seconds):
        self._sock.settimeout(seconds)

    def _fail(self, error):
        self.close()
        raise error

    def sendall(self, data):
        records = []
        counter = self._send_counter
        try:
            for frame in bytes(data).split(b"\0"):
                if frame:
                    records.append(encode_record(self._key, CLIENT_TO_SERVER, counter, frame))
                    counter += 1
        except (ValueError, ConnectionError) as error:
            self._fail(ConnectionError(str(error)))
        self._send_counter = counter
        self._sock.sendall(b"".join(records))

    def recv(self, size):
        while not self._out:
            if self._raw:
                need = 1 + self._raw[0] + TAG_SIZE
                if not 1 <= self._raw[0] <= MAX_PAYLOAD:
                    self._fail(ConnectionError("Invalid Link record length"))
                if len(self._raw) >= need:
                    record = bytes(self._raw[:need])
                    try:
                        frame = decode_record(self._key, SERVER_TO_CLIENT, self._recv_counter, record)
                    except ConnectionError as error:
                        self._fail(error)
                    del self._raw[:need]
                    self._recv_counter += 1
                    self._out = bytearray(frame + b"\0")
                    break
            chunk = self._sock.recv(256)  # timeouts propagate; buffered bytes are kept
            if not chunk:
                return b""
            self._raw.extend(chunk)
        data = bytes(self._out[:size])
        del self._out[:size]
        return data

    def close(self):
        self._sock.close()
