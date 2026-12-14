#!/usr/bin/env python3
"""Keyboard teleoperation for a native OpenMBot robot over Wi-Fi (or USB).

    python scripts/teleop.py --host 10.42.0.230 --key ~/.config/openmbot/link.key
    python scripts/teleop.py --usb /dev/ttyUSB0

Keys: Up/W faster forward, Down/S slower/backward, Left/A turn left, Right/D turn right,
Space or any other key = STOP, +/- change step size, Q quit.
The command is latched; the host renews a 300 ms lease at 10 Hz. If this program dies or the link
drops, the robot stops on its own within about 0.3 s.
"""
import argparse
import curses
import math
import os
import sys
import threading
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from openmbot.native_robot import NativeRobot  # noqa: E402

MAX_LINEAR = 0.20   # m/s, under the firmware's 60 rpm wheel clamp
MAX_ANGULAR = 2.0   # rad/s
LEASE_S = 0.3
RENEW_S = 0.1


class Teleop:
    def __init__(self, robot):
        self.robot = robot
        self.linear = 0.0
        self.angular = 0.0
        self.step = 0.02
        self.armed = False
        self.status = "STOPPED"
        self.sample = None
        self.error = ""
        self.lock = threading.Lock()
        self.running = True

    def set(self, linear, angular):
        with self.lock:
            self.linear = max(-MAX_LINEAR, min(MAX_LINEAR, linear))
            self.angular = max(-MAX_ANGULAR, min(MAX_ANGULAR, angular))

    def stop(self):
        with self.lock:
            self.linear = self.angular = 0.0

    def loop(self):
        while self.running:
            t = time.monotonic()
            with self.lock:
                linear, angular = self.linear, self.angular
            try:
                if abs(linear) < 1e-3 and abs(angular) < 1e-3:
                    if self.armed:
                        self.robot.stop()
                        self.armed = False
                    self.status = "STOPPED"
                else:
                    if not self.armed:
                        self.robot.arm()
                        self.armed = True
                    try:
                        self.robot.command_velocity(linear, angular, LEASE_S)
                        self.status = "DRIVING"
                    except RuntimeError:
                        # The robot dropped the lease (link gap, stall or stop). Never resume on
                        # our own: latch STOP until the operator presses a drive key again.
                        self.stop()
                        self.armed = False
                        self.status = "STOPPED by robot - press a key to drive again"
                self.sample = self.robot.read_sensors()
                self.error = ""
            except Exception as error:  # keep the UI alive; the robot stops on its own
                self.armed = False
                self.status = "LINK ERROR"
                self.error = f"{type(error).__name__}: {error}"[:70]
            time.sleep(max(0.0, RENEW_S - (time.monotonic() - t)))


def ui(screen, teleop, title):
    curses.curs_set(0)
    screen.nodelay(True)
    screen.timeout(50)
    worker = threading.Thread(target=teleop.loop, daemon=True)
    worker.start()
    try:
        while True:
            key = screen.getch()
            with teleop.lock:
                linear, angular, step = teleop.linear, teleop.angular, teleop.step
            if key in (ord("q"), ord("Q")):
                break
            elif key in (curses.KEY_UP, ord("w"), ord("W")):
                teleop.set(linear + step, angular)
            elif key in (curses.KEY_DOWN, ord("s"), ord("S")):
                teleop.set(linear - step, angular)
            elif key in (curses.KEY_LEFT, ord("a"), ord("A")):
                teleop.set(linear, angular + 10 * step)
            elif key in (curses.KEY_RIGHT, ord("d"), ord("D")):
                teleop.set(linear, angular - 10 * step)
            elif key in (ord("+"), ord("=")):
                teleop.step = min(0.05, step + 0.01)
            elif key in (ord("-"), ord("_")):
                teleop.step = max(0.01, step - 0.01)
            elif key != -1:
                teleop.stop()
            draw(screen, teleop, title)
    finally:
        teleop.stop()
        time.sleep(2 * RENEW_S)
        teleop.running = False
        worker.join(timeout=1.0)


def draw(screen, teleop, title):
    screen.erase()
    s = teleop.sample
    lines = [
        f"OpenMBot teleop  {title}",
        "",
        f"  STATE   {teleop.status}",
        f"  linear  {teleop.linear:+.2f} m/s   (max {MAX_LINEAR:.2f})",
        f"  turn    {teleop.angular:+.2f} rad/s (max {MAX_ANGULAR:.1f})",
        f"  step    {teleop.step:.2f} m/s",
        "",
        "  encoders  left {:+9.1f} deg   right {:+9.1f} deg".format(
            math.degrees(s.left_encoder_rad), math.degrees(s.right_encoder_rad))
        if s and s.left_encoder_rad is not None and s.right_encoder_rad is not None else "  encoders  --",
        f"  range     {s.range_m:.2f} m" if s and s.range_m is not None else "  range     --",
        "",
        "  Up/W Down/S  speed    Left/A Right/D  turn",
        "  SPACE (any other key) STOP    +/- step    Q quit",
    ]
    if teleop.error:
        lines.append(f"  ! {teleop.error}")
    for row, text in enumerate(lines):
        try:
            screen.addstr(row, 0, text)
        except curses.error:
            pass
    screen.refresh()


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--host", default="10.42.0.230")
    ap.add_argument("--port", type=int, default=7447)
    ap.add_argument("--key", default="~/.config/openmbot/link.key")
    ap.add_argument("--usb", help="drive over USB instead of Wi-Fi (resets the CyberPi on open)")
    args = ap.parse_args(argv)
    if args.usb:
        robot = NativeRobot.connect_usb(args.usb, timeout_s=15.0, wait_for_startup=True, allow_motion=True)
        title = f"USB {args.usb}"
    else:
        robot = NativeRobot.connect_tcp(args.host, args.port, key=os.path.expanduser(args.key),
                                        timeout_s=3.0, allow_motion=True)
        title = f"Wi-Fi {args.host}:{args.port}"
    with robot:
        curses.wrapper(ui, Teleop(robot), title)
        try:
            robot.stop()
        except Exception:
            pass
    print("teleop ended; robot stopped")


if __name__ == "__main__":
    main()
