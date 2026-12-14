"""Native OpenMBot Link sensors and explicitly selected emulated motion."""

from collections.abc import Callable
from math import isfinite
from os import fspath
import socket
import struct
from threading import Lock
from time import monotonic

from . import _motion_wire, link
from .link_auth import AuthWire, client_handshake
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
        self._emulated_motion = False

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
        allow_motion: bool = False,
    ) -> "NativeRobot":
        """Open a local USB port using pySerial and negotiate a read-only Link session.

        Enable startup waiting when opening the port before Link firmware is ready.
        For an already-running peer, negotiate HELLO immediately.
        """
        validate_device(device)
        if not isfinite(timeout_s) or timeout_s <= 0:
            raise ValueError("Link timeout must be finite and positive")
        port = open_port(device, timeout_s)
        robot = cls.connect(
            _SerialLinkWire(port, timeout_s), timeout_s=timeout_s, wait_for_startup=wait_for_startup,
        )
        if allow_motion:
            # Physical wheels move: opt in explicitly and only when the peer advertises motion.
            if not robot._client.capabilities & _motion_wire.CAPABILITY:
                robot.close()
                raise NotImplementedError("Native Link peer does not advertise motion")
            robot._emulated_motion = True
        return robot

    @classmethod
    def connect_tcp(
        cls, host: str, port: int = 7447, key=None, *, timeout_s: float = 2.0,
        allow_motion: bool = False,
    ) -> "NativeRobot":
        """Open an authenticated Link TCP session; key is 32 bytes or a path to a key file."""
        if not isinstance(host, str) or not host.strip():
            raise ValueError("Provide an explicit robot host")
        if not isfinite(timeout_s) or timeout_s <= 0:
            raise ValueError("Link timeout must be finite and positive")
        if not isinstance(key, (bytes, bytearray)):
            if key is None:
                raise ValueError("Provide the 32-byte Link key or a key file path")
            with open(key, "rb") as handle:
                key = handle.read()
        if len(key) != 32:
            raise ValueError("Link key must be 32 bytes")
        sock = socket.create_connection((host, port), timeout_s)
        try:
            sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            wire = AuthWire(sock, client_handshake(sock, bytes(key)))
        except BaseException:
            sock.close()
            raise
        robot = cls.connect(wire, timeout_s=timeout_s, wait_for_startup=False)
        if allow_motion:
            if not robot._client.capabilities & _motion_wire.CAPABILITY:
                robot.close()
                raise NotImplementedError("Native Link peer does not advertise motion")
            robot._emulated_motion = True
        return robot

    @classmethod
    def connect_emulated(
        cls, path, *, timeout_s: float = 10.0, wait_for_startup: bool = False,
        clock: Callable[[], float] = monotonic,
    ) -> "NativeRobot":
        """Open a local QEMU UART socket that advertises the motion fixture."""
        if not isfinite(timeout_s) or timeout_s <= 0:
            raise ValueError("Link timeout must be finite and positive")
        family = getattr(socket, "AF_UNIX", None)
        if family is None:
            raise NotImplementedError("Native emulation requires Unix-domain socket support")
        wire = socket.socket(family, socket.SOCK_STREAM)
        try:
            wire.settimeout(timeout_s)
            wire.connect(fspath(path))
        except BaseException:
            try:
                wire.close()
            except OSError:
                pass
            raise
        robot = cls.connect(wire, timeout_s=timeout_s, wait_for_startup=wait_for_startup, clock=clock)
        if not robot._client.capabilities & _motion_wire.CAPABILITY:
            try:
                robot.close()
            except OSError:
                pass
            raise NotImplementedError("Native Link peer lacks emulated motion support")
        robot._emulated_motion = True
        return robot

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

    def _motion_request(self, operation, payload=b""):
        with self._lock:
            client = self._client
            if client is None:
                raise ConnectionError("Native Link session is closed")
            if not self._emulated_motion:
                raise NotImplementedError("Native motion requires an emulated session")
            try:
                reply = client.request(operation, payload)
                if reply not in (_motion_wire.ACK, _motion_wire.REFUSED):
                    raise ValueError("Invalid native motion reply")
            except BaseException:
                try:
                    self._close()
                except OSError:
                    pass
                raise
            if reply == _motion_wire.REFUSED:
                raise RuntimeError("Native emulated command refused")

    def arm(self) -> None:
        """Arm the current emulated command session."""
        self._motion_request(_motion_wire.ARM)

    def command_velocity(self, linear_mps: float, angular_rps: float, duration_s: float) -> None:
        """Request a finite velocity in SI units on the emulated session."""
        if not all(map(isfinite, (linear_mps, angular_rps, duration_s))):
            raise ValueError("Motion parameters must be finite")
        if (abs(linear_mps) > _motion_wire.MAX_LINEAR_MM_S / 1000
                or abs(angular_rps) > _motion_wire.MAX_ANGULAR_MRAD_S / 1000
                or not 0.001 <= duration_s <= _motion_wire.MAX_LIFETIME_MS / 1000):
            raise ValueError("Motion parameters exceed the emulated command bounds")
        linear = round(linear_mps * 1000)
        angular = round(angular_rps * 1000)
        if linear == angular == 0:
            self.stop()
            return
        lifetime = int(duration_s * 1000)
        if lifetime / 1000 > duration_s:
            lifetime -= 1
        payload = struct.pack(_motion_wire.DRIVE_FORMAT, linear, angular, lifetime)
        self._motion_request(_motion_wire.DRIVE, payload)

    def stop(self) -> None:
        """Clear the emulated setpoint and disarm after any in-flight I/O."""
        self._motion_request(_motion_wire.STOP)

    def status_flags(self) -> dict:
        """Maintenance/armed/driving flags and remaining maintenance auto-exit seconds.

        Needs firmware with the FLAGS_STATE selector; older firmware does not answer (timeout).
        """
        with self._lock:
            client = self._client
            if client is None:
                raise ConnectionError("Native Link session is closed")
            try:
                return client.flags_state()
            except BaseException:
                try:
                    self._close()
                except OSError:
                    pass
                raise

    def reboot(self) -> None:
        """Ask the robot to restart (Link TCP only, accepted while disarmed). Closes the session."""
        with self._lock:
            client = self._client
            if client is None:
                raise ConnectionError("Native Link session is closed")
            try:
                accepted = client.reboot()
            except BaseException:
                try:
                    self._close()
                except OSError:
                    pass
                raise
            self._close()
        if not accepted:
            raise RuntimeError("robot is armed; reboot refused")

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
