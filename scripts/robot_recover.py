"""Recover a robot stuck in Link maintenance: reboot it, then wait until it answers HELLO again.

  python scripts/robot_recover.py --host 10.42.0.230 [--key ~/.config/openmbot/link.key]
  python scripts/robot_recover.py --usb /dev/ttyUSB0

Wi-Fi sends the authenticated Link REBOOT (accepted only while motion is disarmed).
USB pulses RTS to hard-reset the board (the CH340 wires RTS to EN).
"""

import argparse
from pathlib import Path
import sys
from time import monotonic, sleep

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from openmbot import NativeRobot  # noqa: E402


def usb_hard_reset(device, *, serial_factory=None, pause_s=0.1):
    if serial_factory is None:
        import serial
        serial_factory = serial.Serial
    port = serial_factory(device, 115200)
    try:
        port.dtr = False
        port.rts = True
        sleep(pause_s)
        port.rts = False
    finally:
        port.close()


def wait_for_hello(connect, *, timeout_s=60.0, settle_s=1.0, clock=monotonic, pause=sleep):
    """Retry `connect()` (returns a NativeRobot) until it answers HELLO or the deadline passes."""
    pause(settle_s)  # let the old firmware go down before the first probe
    deadline = clock() + timeout_s
    while True:
        try:
            return connect()
        except (OSError, TimeoutError, ValueError, ConnectionError):
            if clock() >= deadline:
                raise TimeoutError("robot did not answer HELLO after the restart") from None
            pause(0.5)


def describe(robot):
    try:
        return robot.status_flags()
    except (OSError, TimeoutError, ValueError, ConnectionError):
        return "answers HELLO (state flags unavailable on this firmware)"


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    where = ap.add_mutually_exclusive_group(required=True)
    where.add_argument("--host", help="robot Wi-Fi address (Link TCP REBOOT)")
    where.add_argument("--usb", metavar="DEVICE", help="USB serial device (RTS hard reset)")
    ap.add_argument("--key", default="~/.config/openmbot/link.key", help="Link key file (with --host)")
    ap.add_argument("--timeout", type=float, default=60.0, help="seconds to wait for the robot to return")
    args = ap.parse_args(argv)

    if args.host:
        key = str(Path(args.key).expanduser())
        with NativeRobot.connect_tcp(args.host, key=key) as robot:
            robot.reboot()  # raises RuntimeError if the robot is armed
        print("REBOOT acknowledged; waiting for the robot")
        connect = lambda: NativeRobot.connect_tcp(args.host, key=key)  # noqa: E731
    else:
        usb_hard_reset(args.usb)
        print("RTS reset sent; waiting for the robot")
        connect = lambda: NativeRobot.connect_usb(args.usb, timeout_s=2.0, wait_for_startup=False)  # noqa: E731
    with wait_for_hello(connect, timeout_s=args.timeout) as robot:
        print("robot is back:", describe(robot))
    return 0


if __name__ == "__main__":
    sys.exit(main())
