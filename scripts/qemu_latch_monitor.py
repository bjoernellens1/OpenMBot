"""Read a fixture latch from the local QEMU monitor."""

import re
import socket
from time import monotonic


_PROMPT = b"(qemu) "
_TIMEOUT_S = 1.0
_MAX_REPLY_BYTES = 4096
_WORD_REPLY = re.compile(rb"^([0-9a-f]{8,16}):[ \t]+(0x[0-9a-f]{8})\r?$", re.IGNORECASE | re.MULTILINE)


def _read_prompt(wire, deadline):
    received = bytearray()
    while len(received) < _MAX_REPLY_BYTES:
        remaining = deadline - monotonic()
        if remaining <= 0:
            raise TimeoutError("QEMU monitor prompt timed out")
        wire.settimeout(remaining)
        data = wire.recv(min(1024, _MAX_REPLY_BYTES - len(received)))
        if not data:
            raise ConnectionError("QEMU monitor closed before its prompt")
        received.extend(data)
        if received.endswith(_PROMPT):
            return bytes(received)
    raise ValueError("QEMU monitor reply exceeded its size limit")


class LatchMonitor:
    """Read one 32-bit word at a time from the disposable guest over HMP."""

    def __init__(self, path):
        self._path = str(path)
        self._wire = None

    def __enter__(self):
        if self._wire is not None:
            raise RuntimeError("QEMU monitor is already open")
        wire = socket.socket(socket.AF_UNIX)
        deadline = monotonic() + _TIMEOUT_S
        try:
            wire.settimeout(_TIMEOUT_S)
            wire.connect(self._path)
            greeting = _read_prompt(wire, deadline)
            if not greeting.startswith(b"QEMU ") or b" monitor " not in greeting:
                raise ValueError("expected a QEMU human monitor greeting")
        except BaseException:
            wire.close()
            raise
        self._wire = wire
        return self

    def __exit__(self, *_):
        self._close()

    def _close(self):
        wire, self._wire = self._wire, None
        if wire is not None:
            wire.close()

    def read_generation(self, address):
        """Read the aligned guest DRAM address of the build's generation symbol."""
        if type(address) is not int or address % 4 or not 0 <= address <= 0xFFFFFFFC:
            raise ValueError("expected an aligned 32-bit latch address")
        if self._wire is None:
            raise RuntimeError("QEMU monitor is closed")
        deadline = monotonic() + _TIMEOUT_S
        try:
            self._wire.settimeout(_TIMEOUT_S)
            self._wire.sendall(f"xp /1wx 0x{address:x}\n".encode("ascii"))
            words = _WORD_REPLY.findall(_read_prompt(self._wire, deadline))
            if len(words) != 1 or int(words[0][0], 16) != address:
                raise ValueError(f"QEMU monitor did not return one word at 0x{address:x}")
        except (OSError, ValueError):
            self._close()
            raise
        return int(words[0][1], 16)
