#!/usr/bin/env python3
"""Run a short MicroPython snippet on the robot over USB, then reset it back to normal operation.

    python scripts/robot_repl.py "import native_core; print(native_core.modules())"
    python scripts/robot_repl.py --device /dev/ttyUSB0 --file snippet.py

The USB Link owns UART0, so this enters Link MAINTENANCE (motion is blocked meanwhile), runs the
snippet in the raw REPL, prints its output and resets the robot so Wi-Fi teleop works again.
Do not use it while someone is driving.
"""
import argparse
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from openmbot import link  # noqa: E402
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


def run(device, code, timeout=30.0):
    port = open_port(device, 10.0)
    try:
        client = LinkClient(_SerialLinkWire(port, 10.0), timeout_s=10.0)
        client.wait_for(link.STARTUP_DELIMITERS)
        client.hello(resync=True)
        client.request(link.MAINTENANCE)
        client.wait_for(b">>> ")
        port.write(b"\r\x01")
        read_until(port, b"raw REPL; CTRL-B to exit\r\n>", 10)
        port.write(code.encode() + b"\x04")
        read_until(port, b"OK", 10)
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
