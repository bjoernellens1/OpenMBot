#!/usr/bin/env python3
"""Hold-to-drive keyboard teleoperation for a native OpenMBot robot over Wi-Fi (or USB).

    python scripts/teleop.py                     # Wi-Fi, 10.42.0.230, ~/.config/openmbot/link.key
    python scripts/teleop.py --usb /dev/ttyUSB0

Hold Up/W forward, Down/S backward, Left/A turn left, Right/D turn right; release to stop.
1-5 pick the speed level, Space stops immediately, Q quits.

Terminals report key presses and auto-repeats, not releases. A key counts as held while repeats
keep arriving; after the first press it is held through the keyboard's auto-repeat delay
(REPEAT_DELAY_S). Releasing a key therefore stops the robot within RELEASE_S once repeats were
seen. The host renews a 300 ms lease at 20 Hz; if this program dies or the link drops, the robot
stops on its own within about 0.3 s.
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

SPEEDS = (0.04, 0.08, 0.12, 0.16, 0.20)  # m/s; 0.20 is under the firmware's 60 rpm wheel clamp
TURN_PER_SPEED = 8.0                     # rad/s per m/s for in-place turns
ACCEL = 0.6                              # m/s^2 linear ramp, for a smooth feel
ANGULAR_ACCEL = 8.0                      # rad/s^2
LEASE_S = 0.3
TICK_S = 0.05
REPEAT_DELAY_S = 0.7                     # held after the first press (covers typical 250-660 ms delay)
RELEASE_S = 0.15                         # held after the latest auto-repeat
REPEAT_GAP_S = 0.2                       # presses closer than this are auto-repeats

DIRECTIONS = {
    curses.KEY_UP: (1, 0), ord("w"): (1, 0), ord("W"): (1, 0),
    curses.KEY_DOWN: (-1, 0), ord("s"): (-1, 0), ord("S"): (-1, 0),
    curses.KEY_LEFT: (0, 1), ord("a"): (0, 1), ord("A"): (0, 1),
    curses.KEY_RIGHT: (0, -1), ord("d"): (0, -1), ord("D"): (0, -1),
}


def approach(current, target, step):
    return target if abs(target - current) <= step else current + math.copysign(step, target - current)


class Teleop:
    def __init__(self, robot):
        self.robot = robot
        self.level = 1
        self.direction = (0, 0)
        self.first_press = 0.0
        self.last_press = 0.0
        self.repeating = False
        self.linear = self.angular = 0.0
        self.armed = False
        self.status = "STOPPED"
        self.sample = None
        self.error = ""
        self.lock = threading.Lock()
        self.running = True

    def press(self, direction):
        now = time.monotonic()
        with self.lock:
            if direction == self.direction and now - self.last_press < REPEAT_GAP_S:
                self.repeating = True
            elif direction != self.direction or now - self.last_press >= REPEAT_DELAY_S:
                self.direction, self.first_press, self.repeating = direction, now, False
            self.last_press = now

    def halt(self):
        with self.lock:
            self.direction = (0, 0)
            self.linear = self.angular = 0.0

    def target(self, now):
        with self.lock:
            hold = RELEASE_S if self.repeating else REPEAT_DELAY_S
            if self.direction == (0, 0) or now - self.last_press > hold:
                self.direction = (0, 0)
                return 0.0, 0.0
            speed = SPEEDS[self.level]
            return self.direction[0] * speed, self.direction[1] * speed * TURN_PER_SPEED

    def loop(self):
        while self.running:
            start = time.monotonic()
            linear, angular = self.target(start)
            with self.lock:
                self.linear = approach(self.linear, linear, ACCEL * TICK_S) if linear else 0.0
                self.angular = approach(self.angular, angular, ANGULAR_ACCEL * TICK_S) if angular else 0.0
                command = (self.linear, self.angular)
            try:
                if command == (0.0, 0.0):
                    if self.armed:
                        self.robot.stop()  # release = immediate stop, no ramp down
                        self.armed = False
                    if not self.status.startswith("STOPPED by"):
                        self.status = "STOPPED"
                else:
                    if not self.armed:
                        self.robot.arm()
                        self.armed = True
                    try:
                        self.robot.command_velocity(command[0], command[1], LEASE_S)
                        self.status = "DRIVING"
                    except RuntimeError:
                        # The robot dropped the lease (link gap, stall). Never resume on our own:
                        # wait for a fresh key press.
                        self.halt()
                        self.armed = False
                        self.status = "STOPPED by robot - release and press again"
                self.sample = self.robot.read_sensors()
                self.error = ""
            except Exception as error:  # keep the UI alive; the robot stops on its own
                self.armed = False
                self.status = "LINK ERROR"
                self.error = f"{type(error).__name__}: {error}"[:70]
            time.sleep(max(0.0, TICK_S - (time.monotonic() - start)))


def ui(screen, teleop, title):
    curses.curs_set(0)
    screen.nodelay(True)
    worker = threading.Thread(target=teleop.loop, daemon=True)
    worker.start()
    try:
        while True:
            key = screen.getch()
            while key != -1:
                if key in (ord("q"), ord("Q")):
                    return
                if key in DIRECTIONS:
                    if teleop.status.startswith("STOPPED by") and teleop.direction == (0, 0):
                        teleop.status = "STOPPED"
                    teleop.press(DIRECTIONS[key])
                elif ord("1") <= key <= ord("5"):
                    teleop.level = key - ord("1")
                else:
                    teleop.halt()
                key = screen.getch()
            draw(screen, teleop, title)
            time.sleep(0.02)
    finally:
        teleop.halt()
        time.sleep(2 * TICK_S)
        teleop.running = False
        worker.join(timeout=1.0)


def draw(screen, teleop, title):
    screen.erase()
    s = teleop.sample
    lines = [
        f"OpenMBot teleop  {title}",
        "",
        f"  STATE   {teleop.status}",
        f"  speed   level {teleop.level + 1}/5 = {SPEEDS[teleop.level]:.2f} m/s",
        f"  linear  {teleop.linear:+.2f} m/s",
        f"  turn    {teleop.angular:+.2f} rad/s",
        "",
        "  encoders  left {:+9.1f} deg   right {:+9.1f} deg".format(
            math.degrees(s.left_encoder_rad), math.degrees(s.right_encoder_rad))
        if s and s.left_encoder_rad is not None and s.right_encoder_rad is not None else "  encoders  --",
        f"  range     {s.range_m:.2f} m" if s and s.range_m is not None else "  range     --",
        "",
        "  HOLD Up/W Down/S Left/A Right/D to drive, release to stop",
        "  1-5 speed level    SPACE stop    Q quit",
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
