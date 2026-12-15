#!/usr/bin/env python3
"""Run a short MicroPython snippet on the robot over USB, then reset it back to normal operation.

    python scripts/robot_repl.py "import native_core; print(native_core.modules())"
    python scripts/robot_repl.py --device /dev/ttyUSB0 --file snippet.py

The USB Link owns UART0, so this enters Link MAINTENANCE (motion is blocked meanwhile), runs the
snippet in the raw REPL, prints its output and resets the robot so Wi-Fi teleop works again.
The robot leaves maintenance after 60 s of inactivity (no UART0 byte in, no REPL output), so a long
snippet must print periodically; --timeout bounds each wait for output.
Do not use it while someone is driving.
"""
import argparse
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from openmbot._usb import open_port  # noqa: E402
from openmbot.link_client import LinkClient  # noqa: E402
from openmbot.native_robot import _SerialLinkWire  # noqa: E402


def read_until(port, marker, timeout):
    data = bytearray()
    end = time.monotonic() + timeout
    while not data.endswith(marker):
        if time.monotonic() > end:
            raise TimeoutError(bytes(data[-300:]))
        data.extend(port.read(1))
    return bytes(data)


def _raw_paste(port, data):
    """Send code with MicroPython's flow-controlled raw-paste mode (plain raw REPL drops bytes
    of long snippets); falls back to plain raw mode on firmware without raw-paste."""
    port.write(b"\x05A\x01")
    reply = port.read(2)
    if reply != b"R\x01":
        if reply == b"R\x00" or reply[:1] == b"R":
            pass
        read_until(port, b">", 5)
        port.write(data + b"\x04")
        read_until(port, b"OK", 10)
        return
    window = int.from_bytes(port.read(2), "little")
    remaining = window
    i = 0
    while i < len(data):
        while remaining == 0 or port.in_waiting:
            flag = port.read(1)
            if flag == b"\x01":
                remaining += window
            elif flag == b"\x04":
                raise RuntimeError("robot ended raw-paste early")
        n = min(remaining, len(data) - i)
        port.write(data[i:i + n])
        i += n
        remaining -= n
    port.write(b"\x04")
    read_until(port, b"\x04", 10)  # device acknowledges end of data


def run(device, code, timeout=30.0):
    port = open_port(device, 10.0)
    try:
        client = LinkClient(_SerialLinkWire(port, 10.0), timeout_s=10.0)
        client.open_usb_session(wait_for_startup=True)  # ready = HELLO answered (wake preamble + retries)
        client.enter_maintenance()  # retries not-ready/lost requests; Ctrl-C breaks a still-running main.py
        port.write(b"\r\x01")
        read_until(port, b"raw REPL; CTRL-B to exit\r\n>", 10)
        _raw_paste(port, code.encode())
        out = read_until(port, b"\x04", timeout)[:-1].decode(errors="replace")
        err = read_until(port, b"\x04", timeout)[:-1].decode(errors="replace")
        return out, err
    finally:
        try:
            port.write(b"import machine; machine.reset()\x04")  # leave maintenance
            time.sleep(0.3)
        finally:
            port.close()


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("code", nargs="?", help="MicroPython snippet")
    ap.add_argument("--file", help="read the snippet from a file")
    ap.add_argument("--device", default="/dev/ttyUSB0")
    ap.add_argument("--timeout", type=float, default=30.0)
    args = ap.parse_args(argv)
    code = Path(args.file).read_text() if args.file else args.code
    if not code:
        ap.error("give a snippet or --file")
    out, err = run(args.device, code, args.timeout)
    sys.stdout.write(out)
    if err:
        sys.stderr.write(err)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
