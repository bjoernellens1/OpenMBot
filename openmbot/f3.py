"""Internal F3 framing and request/reply transport for the stock USB adapter."""

from collections.abc import Callable
import math
from threading import Lock
from time import monotonic


_START = 0xF3
_END = 0xF4
_MAX_BODY_BYTES = 0xFFFF


def _encode(body: bytes) -> bytes:
    if len(body) > _MAX_BODY_BYTES:
        raise ValueError("F3 body exceeds the 16-bit length field")
    length = len(body).to_bytes(2, "little")
    header = bytes((_START, (_START + sum(length)) & 0xFF))
    return header + length + body + bytes((sum(body) & 0xFF, _END))


class _FrameDecoder:
    def __init__(self, *, max_body_bytes: int = _MAX_BODY_BYTES):
        self._buffer = bytearray()
        self._max_body_bytes = max_body_bytes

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

            body_length = low + (high << 8)
            if body_length > self._max_body_bytes:
                # F3 markers can occur in a body. Do not scan this oversized frame for replies.
                raise ValueError(
                    f"F3 reply declares {body_length} body bytes, limit is {self._max_body_bytes}"
                )
            body_end = 4 + body_length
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
    and body limit. Match a fresh correlation value in the prefix or predicate.
    A failed exchange closes the port. A reconnect starts a new session and
    transmits only a new request.
    """

    def __init__(self, port, *, timeout_s: float = 1.0, clock: Callable[[], float] = monotonic):
        if not math.isfinite(timeout_s) or timeout_s <= 0:
            raise ValueError("F3 timeout must be finite and positive")
        self._port = port
        self._timeout = timeout_s
        self._poll_timeout = min(0.05, timeout_s)
        self._clock = clock
        self._lock = Lock()
        try:
            port.timeout = self._poll_timeout
            port.write_timeout = timeout_s
        except BaseException:
            try:
                self._close()
            except OSError:
                pass
            raise

    def _close(self):
        port, self._port = self._port, None
        if port is not None:
            port.close()

    def close(self):
        with self._lock:
            self._close()

    def exchange(
        self,
        request: bytes,
        *,
        reply_prefix: bytes,
        max_reply_body_bytes: int,
        reply_matches: Callable[[bytes], bool] | None = None,
    ) -> bytes:
        reply = self._exchange(
            request, reply_prefix=reply_prefix, max_reply_body_bytes=max_reply_body_bytes,
            reply_matches=reply_matches, preamble=None, deadline=None,
        )
        assert reply is not None
        return reply

    def _probe(
        self,
        request: bytes,
        *,
        preamble: bytes,
        reply_prefix: bytes,
        max_reply_body_bytes: int,
        reply_matches: Callable[[bytes], bool] | None = None,
        deadline: float,
    ) -> bytes | None:
        """Send a startup preamble and request, retaining the port on silence."""
        if not math.isfinite(deadline):
            raise ValueError("F3 probe deadline must be finite")
        return self._exchange(
            request, reply_prefix=reply_prefix, max_reply_body_bytes=max_reply_body_bytes,
            reply_matches=reply_matches, preamble=preamble, deadline=deadline,
        )

    def _exchange(
        self,
        request: bytes,
        *,
        reply_prefix: bytes,
        max_reply_body_bytes: int,
        reply_matches: Callable[[bytes], bool] | None,
        preamble: bytes | None,
        deadline: float | None,
    ) -> bytes | None:
        if not reply_prefix:
            raise ValueError("F3 reply prefix must not be empty")
        if type(max_reply_body_bytes) is not int or not (
            len(reply_prefix) <= max_reply_body_bytes <= _MAX_BODY_BYTES
        ):
            raise ValueError("F3 reply limit must be an integer that fits the prefix and length field")
        frame = _encode(request)
        if not self._lock.acquire(blocking=False):
            raise RuntimeError("Another F3 exchange is active")

        try:
            port = self._port
            if port is None:
                raise ConnectionError("F3 session is closed")
            allow_silence = deadline is not None
            if deadline is None:
                deadline = self._clock() + self._timeout

            frames = (frame,) if preamble is None else (preamble, frame)
            for outgoing in frames:
                remaining = deadline - self._clock()
                if remaining <= 0:
                    break
                write_timeout = min(self._timeout, remaining)
                if port.write_timeout != write_timeout:
                    port.write_timeout = write_timeout
                if port.write(outgoing) != len(outgoing):
                    raise OSError("Incomplete F3 request write")

            decoder = _FrameDecoder(max_body_bytes=max_reply_body_bytes)
            while self._clock() < deadline:
                read_size = min(256, port.in_waiting) or 1
                remaining = deadline - self._clock()
                if remaining <= 0:
                    break
                read_timeout = min(self._poll_timeout, remaining)
                if port.timeout != read_timeout:
                    port.timeout = read_timeout
                chunk = port.read(read_size)
                if self._clock() >= deadline:
                    break
                for reply in decoder.feed(chunk):
                    if reply.startswith(reply_prefix) and (reply_matches is None or reply_matches(reply)):
                        return reply
            if allow_silence:
                return None
            raise TimeoutError("No matching F3 reply before the deadline")
        except BaseException:
            try:
                self._close()
            except OSError:
                pass
            raise
        finally:
            self._lock.release()
