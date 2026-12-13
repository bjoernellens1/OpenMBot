"""Read-only robot adapter for a stock Live Mode port."""

from collections.abc import Callable
from math import isfinite
import os
from secrets import randbits
from threading import Lock
from time import monotonic, sleep

from .f3 import F3Session
from .sensors import SensorSample
from .stock import _REQUEST_IDS, _request_index, _start_live_session, _validate_startup_timeout
from .stock import read_firmware_version
from .stock_sensors import read_stock_sensors


USB_STARTUP_TIMEOUT_S = 12.0


class StockRobot:
    """Own a stock F3 session and expose the common sensor sample."""

    def __init__(
        self, session: F3Session, *, request_id: int, clock: Callable[[], float],
        _startup_requests: int = 1,
    ):
        self._session = session
        self._clock = clock
        self._request_ids = (
            (request_id + offset) % _REQUEST_IDS for offset in range(_startup_requests, _REQUEST_IDS)
        )
        self._lock = Lock()

    @classmethod
    def connect(
        cls, port, *, request_id: int, timeout_s: float = 1.0,
        startup_timeout_s: float | None = None, clock: Callable[[], float] = monotonic,
    ) -> "StockRobot":
        """Start Live Mode on an open port within the requested startup budget."""
        session, probes = _start_live_session(
            port, request_id=request_id, timeout_s=timeout_s, clock=clock,
            startup_timeout_s=timeout_s if startup_timeout_s is None else startup_timeout_s,
        )
        return cls(session, request_id=request_id, clock=clock, _startup_requests=probes)

    @classmethod
    def connect_usb(
        cls, device: str, *, request_id: int | None = None, timeout_s: float = 1.0,
        boot_wait_s: float = 0.0, startup_timeout_s: float = USB_STARTUP_TIMEOUT_S,
    ) -> "StockRobot":
        """Open a local port, optionally let the board boot, then start Live Mode."""
        if not isinstance(device, str) or not device.strip() or "://" in device or "\0" in device:
            raise ValueError("Provide an explicit local serial port name")
        if not isfinite(timeout_s) or timeout_s <= 0:
            raise ValueError("F3 timeout must be finite and positive")
        if not isfinite(boot_wait_s) or boot_wait_s < 0:
            raise ValueError("Stock USB boot wait must be finite and nonnegative")
        _validate_startup_timeout(startup_timeout_s)
        if request_id is None:
            request_id = randbits(16)
        _request_index(request_id)

        try:
            import serial
        except ModuleNotFoundError as error:
            if error.name != "serial":
                raise
            raise ImportError("USB support requires pySerial: python -m pip install '.[stock-usb]'") from error

        port = serial.Serial(
            port=None, baudrate=115200, bytesize=serial.EIGHTBITS, parity=serial.PARITY_NONE,
            stopbits=serial.STOPBITS_ONE, timeout=min(0.05, timeout_s), write_timeout=timeout_s,
            xonxoff=False, rtscts=False, dsrdtr=False, exclusive=True if os.name == "posix" else None,
        )
        port.port = device
        port.rts = False
        port.dtr = False
        try:
            port.open()
            if boot_wait_s:
                sleep(boot_wait_s)
            return cls.connect(
                port, request_id=request_id, timeout_s=timeout_s, startup_timeout_s=startup_timeout_s,
            )
        except BaseException:
            if port.is_open:
                try:
                    port.close()
                except OSError:
                    pass
            raise

    def __enter__(self) -> "StockRobot":
        return self

    def __exit__(self, *_):
        self.close()

    def close(self):
        self._session.close()

    def _next_request_id(self) -> int:
        request_id = next(self._request_ids, None)
        if request_id is None:
            self.close()
            raise ConnectionError("Stock F3 session exhausted its request IDs")
        return request_id

    def read_firmware_version(self) -> str:
        """Read the stock firmware's reported version."""
        with self._lock:
            return read_firmware_version(self._session, request_id=self._next_request_id())

    def read_sensors(self) -> SensorSample:
        """Read fresh encoder angles and ultrasonic range via one F3 request."""
        with self._lock:
            sample = read_stock_sensors(
                self._session, request_id=self._next_request_id(), clock=self._clock,
            )
        return SensorSample(
            sample.left_encoder_rad, sample.right_encoder_rad, sample.range_m,
            sample.received_at_s, "host_receipt",
        )
