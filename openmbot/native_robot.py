"""Read-only OpenMBot Link adapter for a caller-supplied stream."""

from collections.abc import Callable
from threading import Lock
from time import monotonic

from . import link
from .link_client import LinkClient
from .sensors import SensorSample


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
