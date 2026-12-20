"""Read a fixture latch from the local QEMU monitor."""

from contextlib import contextmanager
import re
import socket
import subprocess
from time import monotonic

from scripts.qemu_console import local_socket_address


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


def word_symbol_address(elf, symbol):
    """Locate a 32-bit data object in the matching unstripped guest image."""
    result = subprocess.run(
        ["readelf", "-sW", elf.resolve()], capture_output=True, text=True, check=True, timeout=5,
    )
    symbols = [line.split() for line in result.stdout.splitlines()]
    addresses = {
        int(fields[1], 16) for fields in symbols
        if len(fields) == 8 and fields[-1] == symbol
        and fields[2:4] == ["4", "OBJECT"] and fields[6] != "UND"
    }
    if len(addresses) != 1:
        raise ValueError(f"the guest ELF must contain one 32-bit {symbol} symbol")
    return addresses.pop()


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
            with local_socket_address(self._path) as address:
                wire.connect(address)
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

    def _command(self, command):
        if self._wire is None:
            raise RuntimeError("QEMU monitor is closed")
        self._wire.settimeout(_TIMEOUT_S)
        self._wire.sendall(command.encode("ascii") + b"\n")
        return _read_prompt(self._wire, monotonic() + _TIMEOUT_S)

    @contextmanager
    def paused(self):
        """Stop the disposable guest while the host-side fixture clock runs."""
        self._command("stop")
        try:
            if b"VM status: paused" not in self._command("info status"):
                raise RuntimeError("QEMU monitor did not pause the guest")
            yield
        finally:
            self._command("cont")

    def read_generation(self, address):
        """Read the aligned guest DRAM address of the build's generation symbol."""
        return self.read_word(address)

    def read_word(self, address):
        """Read one aligned 32-bit word from guest memory."""
        if type(address) is not int or address % 4 or not 0 <= address <= 0xFFFFFFFC:
            raise ValueError("expected an aligned 32-bit latch address")
        try:
            words = _WORD_REPLY.findall(self._command(f"xp /1wx 0x{address:x}"))
            if len(words) != 1 or int(words[0][0], 16) != address:
                raise ValueError(f"QEMU monitor did not return one word at 0x{address:x}")
        except (OSError, ValueError):
            self._close()
            raise
        return int(words[0][1], 16)
