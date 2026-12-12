"""Internal F3 framing and request/reply transport for the stock USB adapter."""

import math
from threading import Lock
from time import monotonic


_START = 0xF3
_END = 0xF4


def _encode(body: bytes) -> bytes:
    if len(body) > 0xFFFF:
        raise ValueError("F3 body exceeds the 16-bit length field")
    length = len(body).to_bytes(2, "little")
    header = bytes((_START, (_START + sum(length)) & 0xFF))
    return header + length + body + bytes((sum(body) & 0xFF, _END))


class _FrameDecoder:
    def __init__(self):
        self._buffer = bytearray()

    def feed(self, data: bytes):
        buffer = self._buffer
        buffer.extend(data)
        while buffer:
            start = buffer.find(_START)
            if start == -1:
                buffer.clear()
                return
            del buffer[:start]
            if len(buffer) < 4:
                return

            low, high = buffer[2:4]
            if buffer[1] != ((_START + low + high) & 0xFF):
                del buffer[0]
                continue

            body_end = 4 + low + (high << 8)
            frame_end = body_end + 2
            if len(buffer) < frame_end:
                return
            body = bytes(buffer[4:body_end])
            checksum, end = buffer[body_end:frame_end]
            if end != _END or checksum != (sum(body) & 0xFF):
                del buffer[0]
                continue

            del buffer[:frame_end]
            yield body


class F3Session:
    """Own one open serial port with pySerial-style reads and timeouts.

    Send one explicit request at a time. The caller supplies a reply prefix
    containing a fresh correlation value. A failed exchange closes the port;
    a reconnect starts a new session and transmits only a new request.
    """

    def __init__(self, port, *, timeout_s: float = 1.0):
        if not math.isfinite(timeout_s) or timeout_s <= 0:
            raise ValueError("F3 timeout must be finite and positive")
        port.timeout = min(0.05, timeout_s)
        port.write_timeout = timeout_s
        self._port = port
        self._timeout = timeout_s
        self._lock = Lock()

    def _close(self):
        port, self._port = self._port, None
        if port is not None:
            port.close()

    def close(self):
        with self._lock:
            self._close()

    def exchange(self, request: bytes, *, reply_prefix: bytes) -> bytes:
        if not reply_prefix:
            raise ValueError("F3 reply prefix must include a correlation value")
        frame = _encode(request)
        if not self._lock.acquire(blocking=False):
            raise RuntimeError("Another F3 exchange is active")

        try:
            port = self._port
            if port is None:
                raise ConnectionError("F3 session is closed")
            deadline = monotonic() + self._timeout
            if port.write(frame) != len(frame):
                raise OSError("Incomplete F3 request write")

            decoder = _FrameDecoder()
            while monotonic() < deadline:
                chunk = port.read(min(256, port.in_waiting) or 1)
                if monotonic() >= deadline:
                    break
                for reply in decoder.feed(chunk):
                    if reply.startswith(reply_prefix):
                        return reply
            raise TimeoutError("No matching F3 reply before the deadline")
        except BaseException:
            try:
                self._close()
            except OSError:
                pass
            raise
        finally:
            self._lock.release()
