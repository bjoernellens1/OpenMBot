"""Synchronous host client for the OpenMBot Link protocol."""

from math import isfinite, radians
import secrets
import struct
from time import monotonic, sleep

from . import link


WAKE_PREAMBLE = bytes(4)  # empty Link frames: wake a light-sleeping robot, ignored by its decoder
_ENCODER_STATE = struct.Struct("<IBii")
_RANGE_STATE = struct.Struct("<IBH")


class LinkClient:
    """Exchange one Link request at a time over a socket-like connection."""

    def __init__(self, wire, *, timeout_s=10.0):
        if not isfinite(timeout_s) or timeout_s <= 0:
            raise ValueError("Link timeout must be finite and positive")
        self._timeout_s = timeout_s
        self.wire = wire
        self.pending = bytearray()
        self.decoder = link.Decoder()
        self.session = link.NO_SESSION
        self.sequence = 0
        self.discarded_before_hello = 0
        self.capabilities = 0

    @staticmethod
    def _remaining(deadline):
        remaining = deadline - monotonic()
        if remaining <= 0:
            raise TimeoutError("Link deadline expired")
        return remaining

    def _read(self, deadline):
        self.wire.settimeout(self._remaining(deadline))
        data = self.wire.recv(256)
        if not data:
            raise ConnectionError("Link transport closed")
        self._remaining(deadline)
        return data

    def wait_for(self, marker, timeout_s=None):
        deadline = monotonic() + (self._timeout_s if timeout_s is None else timeout_s)
        output = bytearray(self.pending)
        self.pending.clear()
        while marker not in output:
            try:
                output.extend(self._read(deadline))
            except BaseException:
                self.pending[:0] = output  # keep a partial marker for the next wait
                raise
        end = output.index(marker) + len(marker)
        self.pending.extend(output[end:])
        return bytes(output[:end])

    def _receive_frame(self, deadline):
        while True:
            for index, value in enumerate(self.pending):
                frame = self.decoder.push(value)
                if frame is not None:
                    del self.pending[:index + 1]
                    return frame
            self.pending[:] = self._read(deadline)

    def _exchange(self, operation, session, sequence, payload=b"", *, resync=False):
        deadline = monotonic() + self._timeout_s
        frame = link.encode(operation, session, sequence, payload)
        self.wire.settimeout(self._remaining(deadline))
        self.wire.sendall(frame)
        while True:
            self._remaining(deadline)
            reply, token, correlated, value = self._receive_frame(deadline)
            if (reply, correlated) == (operation | link.REPLY, sequence):
                break
            if not resync:
                raise ValueError("unexpected reply operation or sequence")
            self.discarded_before_hello += 1
        if operation != link.HELLO and token != session:
            raise ValueError("unexpected reply session")
        return token, value

    def hello(self, *, resync=False):
        token, version = self._exchange(link.HELLO, link.NO_SESSION, secrets.randbits(32), resync=resync)
        if token in (link.NO_SESSION, self.session) or len(version) not in (3, 4):
            raise ValueError("invalid HELLO session or version")
        self.session, self.sequence = token, 0
        self.capabilities = version[3] if len(version) == 4 else 0
        return ".".join(map(str, version[:3]))

    def open_usb_session(self, *, wait_for_startup=False, attempts=4, backoff_s=0.25, startup_timeout_s=None):
        """Negotiate HELLO on a USB serial wire whose robot may be light-sleeping.

        Automatic light sleep stops the robot's UART clock; the first bytes of a host wake the chip and
        can be lost (docs/POWER.md "USB and light sleep"). So a wake preamble of zero delimiters (empty
        frames, ignored by the Link) goes first (unless the robot just booted), startup delimiters are awaited only as a hint (the
        port may have been opened without a reset), and HELLO is retried with backoff.
        """
        if attempts < 1:
            raise ValueError("attempts must be at least 1")
        if startup_timeout_s is None:
            startup_timeout_s = min(self._timeout_s, 5.0)
        booted = False  # the startup delimiters were seen: the robot just booted and is awake
        if wait_for_startup:
            try:
                self.wait_for(link.STARTUP_DELIMITERS, startup_timeout_s)
                booted = True
            except TimeoutError:
                pass  # missed (garbled, or the robot was already running): HELLO below decides
        total = self._timeout_s
        self._timeout_s = max(total / attempts, min(total, 1.0))
        try:
            for attempt in range(attempts):
                try:
                    if attempt or not booted:
                        self.wire.sendall(WAKE_PREAMBLE)
                    return self.hello(resync=True)
                except TimeoutError:
                    if attempt == attempts - 1:
                        raise
                    sleep(backoff_s * (1 << attempt))
        finally:
            self._timeout_s = total

    def enter_maintenance(self, *, total_s=20.0, request_timeout_s=2.0, backoff_s=0.25, prompt=b">>> "):
        """Enter Link MAINTENANCE and wait for the REPL prompt, retrying until total_s elapses.

        A robot that has just reset answers MAINTENANCE with a 1-byte 0 payload while its VM is still
        starting, may miss the request (garbled boot text, light sleep), or may still be running main.py
        (self-test, Wi-Fi join), which delays the prompt. So: retry the request with backoff, and after an
        acknowledgement send Ctrl-C until the prompt appears (it interrupts a running main.py).
        Returns the bytes received up to the prompt. Raises TimeoutError.
        """
        deadline = monotonic() + total_s
        delay = backoff_s
        total, self._timeout_s = self._timeout_s, request_timeout_s
        try:
            while True:
                try:
                    reply = self.request(link.MAINTENANCE)
                except (TimeoutError, ValueError):
                    reply = None
                    try:  # the reply may have been lost after the robot entered maintenance
                        return self.wait_for(prompt, min(0.5, max(0.05, deadline - monotonic())))
                    except TimeoutError:
                        pass
                    try:
                        self.hello(resync=True)
                    except (TimeoutError, ValueError):
                        pass
                if reply == b"":
                    return self._await_prompt(prompt, deadline)
                if monotonic() + delay >= deadline:
                    raise TimeoutError("robot did not enter maintenance (not ready or no reply)")
                sleep(delay)
                delay = min(delay * 2, 2.0)
        finally:
            self._timeout_s = total

    def _await_prompt(self, prompt, deadline):
        received = bytearray()
        while True:
            left = deadline - monotonic()
            if left <= 0:
                raise TimeoutError("REPL prompt did not appear after MAINTENANCE")
            try:
                received += self.wait_for(prompt, min(2.0, left))
                return bytes(received)
            except TimeoutError:
                self.wire.sendall(b"\x03")  # interrupt a running main.py so the REPL is reached

    def request(self, operation, payload=b""):
        self.sequence += 1
        _, value = self._exchange(operation, self.session, self.sequence, payload)
        return value

    def status(self):
        ticks, heap = struct.unpack("<II", self.request(link.STATUS))
        return {"ticks_ms": ticks, "gc_free_bytes": heap}

    def battery_state(self):
        ticks, valid, percent = struct.unpack("<IBB", self.request(link.READ_STATE))
        if valid not in (0, 1) or percent > 100 or (not valid and percent):
            raise ValueError("invalid battery state payload")
        return {"ticks_ms": ticks, "battery_percent": percent if valid else None}

    def encoder_state(self):
        value = self.request(link.READ_STATE, bytes((link.ENCODER_STATE,)))
        if len(value) != _ENCODER_STATE.size:
            raise ValueError("invalid encoder state length")
        ticks, valid, left, right = _ENCODER_STATE.unpack(value)
        if valid & ~3 or (left and not (valid & 1)) or (right and not (valid & 2)):
            raise ValueError("invalid encoder state payload")
        return {
            "ticks_ms": ticks,
            "left_encoder_rad": radians(left) if valid & 1 else None,
            "right_encoder_rad": radians(right) if valid & 2 else None,
        }

    def range_state(self):
        value = self.request(link.READ_STATE, bytes((link.RANGE_STATE,)))
        if len(value) != _RANGE_STATE.size:
            raise ValueError("invalid range state length")
        ticks, valid, millimetres = _RANGE_STATE.unpack(value)
        if valid not in (0, 1) or (valid and not 30 <= millimetres < 3000) or (not valid and millimetres):
            raise ValueError("invalid range state payload")
        return {"ticks_ms": ticks, "range_m": millimetres / 1000 if valid else None}

    def clock(self):
        """One CLOCK exchange: device receive and transmit times (esp_timer us)."""
        value = self.request(link.CLOCK)
        if len(value) != 16:
            raise ValueError("invalid clock reply length")
        return struct.unpack("<QQ", value)

    def _stamped(self, selector, fmt):
        value = self.request(link.READ_STATE, bytes((selector | link.STAMPED,)))
        if len(value) != struct.calcsize(fmt):
            raise ValueError("invalid stamped state length")
        return struct.unpack(fmt, value)

    def battery_state_stamped(self):
        ticks, valid, percent, stamp = self._stamped(link.BATTERY_STATE, "<IBBQ")
        if valid not in (0, 1) or percent > 100 or (not valid and percent):
            raise ValueError("invalid battery state payload")
        return {"ticks_ms": ticks, "battery_percent": percent if valid else None,
                "device_time_us": stamp if valid else None}

    def encoder_state_stamped(self):
        ticks, valid, left, right, left_us, right_us = self._stamped(link.ENCODER_STATE, "<IBiiQQ")
        if valid & ~3 or (left and not (valid & 1)) or (right and not (valid & 2)):
            raise ValueError("invalid encoder state payload")
        return {
            "ticks_ms": ticks,
            "left_encoder_rad": radians(left) if valid & 1 else None,
            "right_encoder_rad": radians(right) if valid & 2 else None,
            "left_device_time_us": left_us if valid & 1 else None,
            "right_device_time_us": right_us if valid & 2 else None,
        }

    def range_state_stamped(self):
        ticks, valid, millimetres, stamp = self._stamped(link.RANGE_STATE, "<IBHQ")
        if valid not in (0, 1) or (valid and not 30 <= millimetres < 3000) or (not valid and millimetres):
            raise ValueError("invalid range state payload")
        return {"ticks_ms": ticks, "range_m": millimetres / 1000 if valid else None,
                "device_time_us": stamp if valid else None}

    def flags_state(self):
        value = self.request(link.READ_STATE, bytes((link.FLAGS_STATE,)))
        if len(value) not in (3, 20):
            raise ValueError("invalid flags state length")
        flags, remaining = value[0], value[1] | value[2] << 8
        if flags & ~7:
            raise ValueError("invalid flags state payload")
        return {
            "maintenance": bool(flags & link.FLAG_MAINTENANCE),
            "armed": bool(flags & link.FLAG_ARMED),
            "driving": bool(flags & link.FLAG_DRIVING),
            "maintenance_idle_s": remaining,
            **({"stop_reason": value[3], "stop_counts": tuple(value[4:20])} if len(value) == 20 else {}),
        }

    def reboot(self):
        """Request a restart; True if the robot accepted (it was disarmed)."""
        value = self.request(link.REBOOT)
        if value not in (b"\x00", b"\x01"):
            raise ValueError("invalid reboot reply")
        return value == b"\x01"

    def ping(self, payload):
        if self.request(link.PING, payload) != payload:
            raise ValueError("unexpected PING echo")
