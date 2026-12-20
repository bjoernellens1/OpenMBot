"""Virtual UART and MicroPython raw REPL helpers for the QEMU smoke tests."""

from contextlib import contextmanager
import os
import socket
import subprocess
import sys
from time import monotonic, sleep


_TIMEOUT_S = 8
_CONSOLE_LIMIT = 65536
_LINUX_SOCKET_PATH_MAX = 107


@contextmanager
def local_socket_address(path):
    """Keep long Linux workspace paths within the Unix socket address limit."""
    address = os.fspath(path)
    if sys.platform != "linux" or len(os.fsencode(address)) <= _LINUX_SOCKET_PATH_MAX:
        yield address
        return

    parent, name = os.path.split(os.fsdecode(address))
    # QEMU binds the basename in its working directory. Resolve that same
    # socket through an open directory rather than changing the host's cwd.
    directory = os.open(parent or ".", os.O_PATH | os.O_DIRECTORY)
    try:
        yield f"/proc/self/fd/{directory}/{name}"
    finally:
        os.close(directory)


@contextmanager
def connect_uart(path, process):
    deadline = monotonic() + _TIMEOUT_S
    with socket.socket(socket.AF_UNIX) as peer:
        while process.poll() is None and monotonic() < deadline:
            try:
                with local_socket_address(path) as address:
                    peer.connect(address)
            except (FileNotFoundError, ConnectionRefusedError):
                sleep(0.05)
            else:
                peer.settimeout(_TIMEOUT_S)
                yield peer
                return
    raise RuntimeError(f"QEMU did not open {path.name}")


def read_console(peer, marker, stage, *, timeout_s=_TIMEOUT_S):
    deadline = monotonic() + timeout_s
    output = bytearray()
    while len(output) < _CONSOLE_LIMIT:
        remaining = deadline - monotonic()
        if remaining <= 0:
            break
        peer.settimeout(remaining)
        try:
            chunk = peer.recv(4096)
        except TimeoutError:
            break
        if not chunk:
            break
        output.extend(chunk)
        if output.endswith(marker):
            return bytes(output)
    raise RuntimeError(f"guest console did not complete {stage}")


def send_program(console, program):
    # Pace raw REPL input to stay within the emulated UART receiver's buffer.
    content = program.encode()
    for offset in range(0, len(content), 16):
        console.sendall(content[offset:offset + 16])
        sleep(0.012)
    console.sendall(b"\x04")


def read_program(console, stage, *, timeout_s=_TIMEOUT_S):
    response = read_console(console, b"\x04>", stage, timeout_s=timeout_s)
    if not (response.startswith(b"OK") and response.endswith(b"\x04\x04>")):
        raise RuntimeError(f"guest program failed during {stage}")
    return response[2:-3].decode("ascii").strip()


@contextmanager
def boot_qemu(qemu, directory, *, uart2=False, accelerated=False, monitor=False):
    """Boot the workspace's disposable flash copy and expose serial sockets."""
    command = [
        qemu, "-nographic", "-machine", "esp32", "-m", "4M", "-nic", "none",
        "-monitor", "unix:monitor.sock,server=on,wait=off" if monitor else "none",
        "-serial", "unix:console.sock,server=on,wait=on",
        "-drive", "file=flash.bin,if=mtd,format=raw",
    ]
    if uart2:
        command.extend(["-serial", "null", "-serial", "unix:mbuild.sock,server=on,wait=off"])
    if accelerated:
        command.extend(["-icount", "shift=7,sleep=off"])
    with subprocess.Popen(command, cwd=directory, stdin=subprocess.DEVNULL,
                          stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL) as process:
        try:
            yield process
        finally:
            if process.poll() is None:
                process.terminate()
                try:
                    process.wait(timeout=2)
                except subprocess.TimeoutExpired:
                    process.kill()
