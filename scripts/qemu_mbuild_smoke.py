"""Verify the firmware mBuild driver against OpenMBot's virtual starter shield."""

import argparse
from contextlib import contextmanager
import hashlib
import json
import math
from pathlib import Path
import shutil
import socket
import subprocess
from tempfile import TemporaryDirectory
from time import monotonic, sleep

from openmbot.sim import Robot
from openmbot.virtual_mbuild import StarterShield


_FLASH_SIZE = 8 * 1024 * 1024
_TIMEOUT_S = 8
_CONSOLE_LIMIT = 65536


@contextmanager
def _connect_uart(path, process):
    deadline = monotonic() + _TIMEOUT_S
    with socket.socket(socket.AF_UNIX) as peer:
        while process.poll() is None and monotonic() < deadline:
            try:
                peer.connect(str(path))
            except (FileNotFoundError, ConnectionRefusedError):
                sleep(0.05)
            else:
                peer.settimeout(_TIMEOUT_S)
                yield peer
                return
    raise RuntimeError(f"QEMU did not open {path.name}")


def _read_console(peer, marker, stage):
    deadline = monotonic() + _TIMEOUT_S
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


def _send_program(console, program):
    # Pace raw REPL input to stay within the emulated UART receiver's buffer.
    content = program.encode()
    for offset in range(0, len(content), 16):
        console.sendall(content[offset:offset + 16])
        sleep(0.012)
    console.sendall(b"\x04")


def _read_program(console, stage):
    response = _read_console(console, b"\x04>", stage)
    if not (response.startswith(b"OK") and response.endswith(b"\x04\x04>")):
        raise RuntimeError(f"guest program failed during {stage}")
    return response[2:-3].decode("ascii").strip()


def _exchange(console, bus, shield, expression, expected_request, expected_value,
              *, corrupt_checksum=False):
    _send_program(console, f"print({expression})\n")
    request = bytearray()
    reply = bytearray()
    while len(request) < len(expected_request):
        chunk = bus.recv(min(3, len(expected_request) - len(request)))
        if not chunk:
            raise RuntimeError("guest UART2 closed during a request")
        request.extend(chunk)
        reply.extend(shield.feed(chunk))
    if request != expected_request or not reply:
        raise RuntimeError("unexpected mBuild request on UART2")
    if corrupt_checksum:
        reply[-2] ^= 1
    bus.sendall(reply)
    value = json.loads(_read_program(console, expression))
    if value != expected_value:
        raise RuntimeError(f"unexpected firmware reply for {expression}")
    return value


def _probe(console, bus, report):
    robot = Robot()
    shield = StarterShield(robot)
    console.sendall(b"\x01")
    _read_console(console, b"CTRL-B to exit\r\n>", "raw REPL entry")
    _send_program(console, """import sys
from makeblock.mbuild import engine
from makeblock.mbuild.transport import UARTTransport
from makeblock.board import cyberpi
assert cyberpi.MBUILD_UART_ID == 2
shield = engine.Device(0x6707, UARTTransport(timeout=1000), block=1)
print("%d.%d.%d" % sys.implementation.version[:3])
""")
    report["micropython_version"] = _read_program(console, "driver setup")
    report["uart"] = 2
    exchanges = report["exchanges"]
    battery_call = 'shield.call("power_get_battery_level", read_size=8)'
    battery_request = bytes.fromhex("f00167077968f7")
    for sample, corrupt, expected in (("bad_checksum", True, 0), ("valid", False, 48)):
        value = _exchange(console, bus, shield, battery_call, battery_request, [expected],
                          corrupt_checksum=corrupt)
        exchanges.append({"query": "battery_percent", "sample": sample, "value": value[0]})

    requests = (bytes.fromhex("f00167071a010af7"), bytes.fromhex("f00167071a020bf7"))
    for sample, angles in (("at_rest", (0, 0)), ("after_turn", (-60, 60))):
        if sample == "after_turn":
            robot.drive(0.0, math.pi / 6, 1.0)
        for port, (request, angle) in enumerate(zip(requests, angles), start=1):
            expression = f'shield.call("encoder_motor_get_positon", {port}, read_size=13)'
            value = _exchange(console, bus, shield, expression, request, [port - 1, angle])
            exchanges.append({"query": "encoder_degrees", "sample": sample,
                              "port": port, "value": value[1]})


def _run(qemu, directory, report):
    command = [
        qemu, "-nographic", "-machine", "esp32", "-m", "4M", "-monitor", "none",
        "-serial", "unix:console.sock,server=on,wait=on",
        "-serial", "null",
        "-serial", "unix:mbuild.sock,server=on,wait=off",
        "-drive", "file=flash.bin,if=mtd,format=raw",
    ]
    with subprocess.Popen(command, cwd=directory, stdin=subprocess.DEVNULL,
                          stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL) as process:
        try:
            with _connect_uart(directory / "console.sock", process) as console:
                _read_console(console, b">>> ", "normal boot")
                with _connect_uart(directory / "mbuild.sock", process) as bus:
                    _probe(console, bus, report)
        finally:
            if process.poll() is None:
                process.terminate()
                try:
                    process.wait(timeout=2)
                except subprocess.TimeoutExpired:
                    process.kill()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--qemu", required=True, help="Espressif qemu-system-xtensa executable")
    parser.add_argument("--flash", required=True, type=Path, help="prepared 8 MiB emulated flash image")
    args = parser.parse_args()
    report = {"passed": False, "exchanges": []}
    try:
        if not args.flash.is_file():
            raise ValueError("emulated flash must be a regular file")
        qemu = shutil.which(args.qemu)
        if qemu is None:
            raise ValueError("Espressif QEMU executable was not found")
        qemu = str(Path(qemu).resolve())
        version = subprocess.run([qemu, "--version"], capture_output=True, text=True,
                                 timeout=_TIMEOUT_S, check=True)
        report["qemu_version"] = version.stdout.split("\n", 1)[0].strip()
        with args.flash.open("rb") as source:
            image = source.read(_FLASH_SIZE + 1)
        if len(image) != _FLASH_SIZE:
            raise ValueError("expected an 8 MiB emulated flash image")
        report["flash_sha256"] = hashlib.sha256(image).hexdigest()
        with TemporaryDirectory(prefix="mbot-qemu-") as scratch:
            directory = Path(scratch)
            (directory / "flash.bin").write_bytes(image)
            _run(qemu, directory, report)
        report["passed"] = True
    except (OSError, RuntimeError, ValueError, subprocess.SubprocessError) as error:
        report["error"] = str(error)
    print(json.dumps(report, indent=2))
    return 0 if report["passed"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
