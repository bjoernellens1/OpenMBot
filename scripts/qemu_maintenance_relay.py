"""Expose a disposable QEMU UART socket on a local pseudoterminal."""

from contextlib import contextmanager
import os
from pathlib import Path
import socket
import subprocess
from tempfile import TemporaryDirectory
from time import monotonic, sleep

from scripts.qemu_console import local_socket_address


_STARTUP_TIMEOUT_S = 8
_DEVPTS = Path("/dev/pts")


def _wait_for_port(link, relay):
    deadline = monotonic() + _STARTUP_TIMEOUT_S
    while monotonic() < deadline:
        if relay.poll() is not None:
            detail = relay.stderr.read(2048).decode(errors="replace").strip()
            raise RuntimeError(f"QEMU UART relay exited before exposing a PTY: {detail}")
        try:
            port = link.resolve(strict=True)
        except FileNotFoundError:
            sleep(0.02)
            continue
        if port.parent != _DEVPTS or not port.name.isdecimal() or not port.is_char_device():
            raise RuntimeError("QEMU UART relay did not allocate a /dev/pts terminal")
        return port
    raise TimeoutError("QEMU UART relay did not expose a PTY before its deadline")


@contextmanager
def maintenance_port(uart_path, directory):
    """Yield the PTY attached to a QEMU UART while the relay owns the socket."""
    with TemporaryDirectory(prefix="maint-", dir=directory) as scratch, socket.socket(socket.AF_UNIX) as uart:
        uart.settimeout(_STARTUP_TIMEOUT_S)
        with local_socket_address(uart_path) as address:
            uart.connect(address)
        uart.setblocking(True)
        fd = uart.fileno()
        command = ["socat", f"FD:{fd}", "PTY,link=terminal,raw,echo=0,mode=0600,wait-slave"]
        with subprocess.Popen(command, cwd=scratch, pass_fds=(fd,), stdin=subprocess.DEVNULL,
                              stdout=subprocess.DEVNULL, stderr=subprocess.PIPE) as relay:
            try:
                port = _wait_for_port(Path(scratch) / "terminal", relay)
                # Keep the slave open while separate mpremote commands reconnect.
                slave = os.open(port, os.O_RDONLY | os.O_NOCTTY | os.O_NONBLOCK)
                try:
                    yield port
                finally:
                    os.close(slave)
            finally:
                if relay.poll() is None:
                    relay.terminate()
                    try:
                        relay.wait(timeout=2)
                    except subprocess.TimeoutExpired:
                        relay.kill()
