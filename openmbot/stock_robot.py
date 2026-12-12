"""Read-only robot adapter for a caller-supplied stock Live Mode port."""

from collections.abc import Callable
from itertools import chain
from threading import Lock
from time import monotonic

from .f3 import F3Session
from .sensors import SensorSample
from .stock import open_live_session
from .stock_sensors import read_stock_sensors


class StockRobot:
    """Own a stock F3 session and expose the common sensor sample."""

    def __init__(self, session: F3Session, *, request_id: int, clock: Callable[[], float]):
        self._session = session
        self._clock = clock
        self._request_ids = chain(range(request_id + 1, 0x10000), range(request_id))
        self._lock = Lock()

    @classmethod
    def connect(
        cls, port, *, request_id: int, timeout_s: float = 1.0,
        clock: Callable[[], float] = monotonic,
    ) -> "StockRobot":
        """Start Live Mode on an open port using an unused probe request ID."""
        session = open_live_session(port, request_id=request_id, timeout_s=timeout_s, clock=clock)
        return cls(session, request_id=request_id, clock=clock)

    def __enter__(self) -> "StockRobot":
        return self

    def __exit__(self, *_):
        self.close()

    def close(self):
        self._session.close()

    def read_sensors(self) -> SensorSample:
        """Read fresh encoder angles and ultrasonic range via one F3 request."""
        with self._lock:
            request_id = next(self._request_ids, None)
            if request_id is None:
                self.close()
                raise ConnectionError("Stock F3 session exhausted its request IDs")
            sample = read_stock_sensors(self._session, request_id=request_id, clock=self._clock)
        return SensorSample(
            sample.left_encoder_rad, sample.right_encoder_rad, sample.range_m,
            sample.received_at_s, "host_receipt",
        )
