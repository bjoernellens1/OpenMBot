"""Read-only OpenMBot Link adapter for a serial or socket-like stream."""

from collections.abc import Callable
from math import isfinite
from threading import Lock
from time import monotonic

from . import link
from ._usb import open_port, validate_device
from .link_client import LinkClient
from .sensors import SensorSample


class _SerialLinkWire:
    """Adapt pySerial's bounded reads and writes to the Link stream interface."""

    def __init__(self, port, timeout_s):
        self._port = port
        self._timeout_s = timeout_s

    def settimeout(self, seconds):
        self._timeout_s = seconds

    def recv(self, size):
        self._port.timeout = self._timeout_s
        data = self._port.read(min(size, max(1, self._port.in_waiting)))
        if not data:
            raise TimeoutError("Link serial read deadline expired")
        return data

    def sendall(self, data):
        self._port.write_timeout = self._timeout_s
        if self._port.write(data) != len(data):
            raise ConnectionError("Incomplete Link serial write")

    def close(self):
        self._port.close()


class NativeRobot:
    """Own one OpenMBot Link stream and expose the common sensor sample."""

    def __init__(self, client: LinkClient, *, clock: Callable[[], float]):
        self._client = client
        self._clock = clock
        self._lock = Lock()

    @classmethod
    def connect(
        cls, wire, *, timeout_s: float = 10.0, wait_for_startup: bool = False,
        clock: Callable[[], float] = monotonic,
    ) -> "NativeRobot":
        """Take ownership of an open socket-like stream and negotiate a new session."""
        try:
            client = LinkClient(wire, timeout_s=timeout_s)
            if wait_for_startup:
                client.wait_for(link.STARTUP_DELIMITERS)
            client.hello(resync=True)
            return cls(client, clock=clock)
        except BaseException:
            try:
                wire.close()
            except OSError:
                pass
            raise

    @classmethod
    def connect_usb(
        cls, device: str, *, timeout_s: float = 10.0, wait_for_startup: bool = False,
    ) -> "NativeRobot":
        """Open a local USB port using pySerial and negotiate a read-only Link session.

        Enable startup waiting when opening the port before Link firmware is ready.
        For an already-running peer, negotiate HELLO immediately.
        """
        validate_device(device)
        if not isfinite(timeout_s) or timeout_s <= 0:
            raise ValueError("Link timeout must be finite and positive")
        port = open_port(device, timeout_s)
        return cls.connect(
            _SerialLinkWire(port, timeout_s), timeout_s=timeout_s, wait_for_startup=wait_for_startup,
        )

    def __enter__(self):
        return self

    def __exit__(self, *_):
        self.close()

    def _close(self):
        client, self._client = self._client, None
        if client is not None:
            client.wire.close()

    def close(self):
        with self._lock:
            self._close()

    def read_sensors(self) -> SensorSample:
        """Read advertised topics in SI units and stamp final host receipt."""
        with self._lock:
            client = self._client
            if client is None:
                raise ConnectionError("Native Link session is closed")
            capabilities = client.capabilities
            if not capabilities & (link.ENCODER_STATE | link.RANGE_STATE):
                raise NotImplementedError("Native Link peer advertises no supported sensors")

            left = right = range_m = None
            try:
                if capabilities & link.ENCODER_STATE:
                    encoders = client.encoder_state()
                    left = encoders["left_encoder_rad"]
                    right = encoders["right_encoder_rad"]
                if capabilities & link.RANGE_STATE:
                    range_m = client.range_state()["range_m"]
                return SensorSample(left, right, range_m, self._clock(), "host_receipt")
            except BaseException:
                try:
                    self._close()
                except OSError:
                    pass
                raise
