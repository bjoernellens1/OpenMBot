"""Deterministic, in-process serial endpoint for headless protocol fixtures."""

from collections.abc import Callable
from heapq import heappop, heappush
from itertools import count
import math


class VirtualSerial:
    """The peer handles writes synchronously and schedules bytes on a virtual clock.

    Reads advance the clock to the next fragment, disconnect or read timeout.
    A peer can drop a reply by scheduling nothing. Create a fresh endpoint to
    reconnect. Only finite read timeouts are supported.
    """

    def __init__(self, on_write: Callable[[bytes, "VirtualSerial"], None]):
        self._on_write = on_write
        self._now = 0.0
        self._open = self._attached = True
        self._rx = bytearray()
        self._events: list[tuple[float, int, bytes | None]] = []
        self._order = count()
        self.timeout = 0.0
        self.write_timeout = 0.0

    def monotonic(self) -> float:
        return self._now

    @property
    def is_open(self) -> bool:
        return self._open

    def queue_rx(self, data: bytes, *, delay_s: float = 0.0):
        """Schedule raw bytes from the peer, relative to the current time."""
        self._schedule(bytes(data), delay_s)

    def disconnect(self, *, delay_s: float = 0.0):
        """Schedule a detached cable. The host still owns its open handle."""
        self._schedule(None, delay_s)

    def _schedule(self, data, delay_s):
        self._receive_due()
        when = self._now + delay_s
        if delay_s < 0 or not math.isfinite(when):
            raise ValueError("Virtual serial delay must be finite and nonnegative")
        heappush(self._events, (when, next(self._order), data))

    def _receive_due(self):
        if not self._open:
            raise OSError("Virtual serial port is closed")
        while self._events and self._events[0][0] <= self._now:
            _, _, data = heappop(self._events)
            if data is None:
                self._attached = False
                self._rx.clear()
                self._events.clear()
                break
            self._rx.extend(data)
        if not self._attached:
            raise OSError("Virtual serial peer detached")

    @property
    def in_waiting(self) -> int:
        self._receive_due()
        return len(self._rx)

    def read(self, size: int) -> bytes:
        self._receive_due()
        deadline = self._now + self.timeout
        if size < 0 or self.timeout < 0 or not math.isfinite(deadline):
            raise ValueError("Virtual serial read needs nonnegative size and a finite timeout")
        while len(self._rx) < size and self._now < deadline:
            self._now = min(deadline, self._events[0][0]) if self._events else deadline
            self._receive_due()
        result = bytes(self._rx[:size])
        del self._rx[:size]
        return result

    def write(self, data: bytes) -> int:
        self._receive_due()
        payload = bytes(data)
        self._on_write(payload, self)
        return len(payload)

    def close(self):
        self._open = False
        self._rx.clear()
        self._events.clear()
