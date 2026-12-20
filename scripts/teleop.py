#!/usr/bin/env python3
"""Hold-to-drive keyboard teleoperation for a native OpenMBot robot over Wi-Fi (or USB).

    python scripts/teleop.py                     # Wi-Fi, 10.42.0.230, ~/.config/openmbot/link.key
    python scripts/teleop.py --usb /dev/ttyUSB0

Layout as ros2 teleop_twist_keyboard (u i o / j k l / m , .) plus arrows; hold to drive, release to
stop, hold several keys to blend forward and turn. q/z scale both speeds, w/x linear, e/c angular,
1-9,0 speed limit 1-10, k or Space stop, Esc or Ctrl-C quit.
In terminals with the kitty keyboard protocol (ghostty, kitty, WezTerm, foot) real key releases are
used and forward+turn can be held together; elsewhere a timing fallback is used.
1-5 pick the speed level, Space stops immediately, Q quits.

Terminals report key presses and auto-repeats, not releases. A single tap is a short nudge
(NUDGE_S). Holding a key drives continuously once the keyboard's auto-repeat starts, and releasing
it stops the robot within RELEASE_S. The host renews a 300 ms lease at 20 Hz; if this program dies or the link drops, the robot
stops on its own within about 0.3 s.
"""
import argparse
try:
    import curses
except ImportError:  # Windows: no curses; the web app imports this module for Teleop only
    curses = None
import math
import os
import re
import select
import sys
import threading
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from openmbot import _motion_wire  # noqa: E402
from openmbot.diagnostics import LinkDiagnostics  # noqa: E402
from openmbot.native_robot import NativeRobot  # noqa: E402
from openmbot.robot_factory import PROTOCOLS, connect_robot  # noqa: E402

# keys 1-9, 0: ten speed limits (m/s, rad/s); level 10 is near the firmware's 180 rpm wheel clamp
PRESETS = tuple((round(0.085 * n, 3), round(0.4 * n, 1)) for n in range(1, 11))  # level 10 = 0.85 m/s, 4.0 rad/s
MAX_SPEED = _motion_wire.MAX_LINEAR_MM_S / 1000
MAX_TURN = _motion_wire.MAX_ANGULAR_MRAD_S / 1000           # host caps; the firmware clamps wheel rpm on top
ACCEL = 0.6                              # m/s^2 linear ramp, for a smooth feel
ANGULAR_ACCEL = 8.0                      # rad/s^2
LEASE_S = 0.3
TICK_S = 0.05
NUDGE_S = 0.6                            # fallback mode: first press is held through the auto-repeat delay
REPEAT_DELAY_S = 0.7                     # a second press within this counts as auto-repeat (hold)
RELEASE_GRACE_S = 0.12                   # release debounce in key-release mode
RELEASE_S = 0.15                         # held after the latest auto-repeat

TWIST = {  # teleop_twist_keyboard layout, plus arrows and WASD
    ord("i"): (1, 0), ord("u"): (1, 1), ord("o"): (1, -1),
    ord("j"): (0, 1), ord("l"): (0, -1),
    ord(","): (-1, 0), ord("m"): (-1, -1), ord("."): (-1, 1),
}
DIRECTIONS = {**TWIST,
    **({curses.KEY_UP: (1, 0), curses.KEY_DOWN: (-1, 0),
        curses.KEY_LEFT: (0, 1), curses.KEY_RIGHT: (0, -1)} if curses else {}),
}


def approach(current, target, step):
    return target if abs(target - current) <= step else current + math.copysign(step, target - current)


LOG = None


def log(*fields):
    if LOG:
        LOG.write(f"{time.monotonic():.3f} " + " ".join(map(str, fields)) + "\n")
        LOG.flush()


class Teleop:
    def __init__(self, robot, diagnostics=None):
        self.robot = robot
        self.diagnostics = diagnostics if diagnostics is not None else LinkDiagnostics(robot)
        self.debug = False  # 'g' toggles the diagnostics block
        self.speed, self.turn = PRESETS[1]  # limit 2
        self.direction = (0, 0)
        self.first_press = 0.0
        self.last_press = 0.0
        self.repeating = False
        self.held = None  # direction -> release deadline, when the terminal reports releases
        self.linear = self.angular = 0.0
        self.armed = False
        self.refusals = 0
        self.rearms = 0  # immediate re-arms after "not armed" (lease expiry), not counted as refusals
        self.status = "STOPPED"
        self.sample = None
        self.error = ""
        self.lock = threading.Lock()
        self.running = True

    def press(self, direction):
        now = time.monotonic()
        with self.lock:
            if direction == self.direction and now - self.last_press < REPEAT_DELAY_S:
                self.repeating = True
            else:
                self.direction, self.first_press, self.repeating = direction, now, False
            self.last_press = now

    def key(self, direction, down):
        with self.lock:
            if self.held is None:
                self.held = {}
            # Some terminals/multiplexers turn auto-repeat into press/release pairs: a release only
            # takes effect if no new press follows within RELEASE_GRACE_S.
            self.held[direction] = math.inf if down else time.monotonic() + RELEASE_GRACE_S

    def scale(self, key):
        """teleop_twist_keyboard scaling: q/z both, w/x linear, e/c angular (+/-10%); 1-9,0 speed limit 1-10."""
        f = {"q": (1.1, 1.1), "z": (0.9, 0.9), "w": (1.1, 1.0), "x": (0.9, 1.0),
             "e": (1.0, 1.1), "c": (1.0, 0.9)}.get(key)
        with self.lock:
            if f:
                self.speed = max(0.01, min(MAX_SPEED, self.speed * f[0]))
                self.turn = max(0.05, min(MAX_TURN, self.turn * f[1]))
            elif len(key) == 1 and key.isdigit():
                self.speed, self.turn = PRESETS[(int(key) or 10) - 1]
            else:
                return False
        return True

    def halt(self):
        with self.lock:
            if self.held is not None:
                self.held.clear()
            self.direction = (0, 0)
            self.linear = self.angular = 0.0

    def target(self, now):
        with self.lock:
            if self.held is not None:
                active = [d for d, until in self.held.items() if until > now]
                forward = sum(d[0] for d in active)
                turn = sum(d[1] for d in active)
                return (max(-1, min(1, forward)) * self.speed,
                        max(-1, min(1, turn)) * self.turn)
            held = (now - self.last_press <= RELEASE_S) if self.repeating else (now - self.first_press <= NUDGE_S)
            if self.direction == (0, 0) or not held:
                self.direction = (0, 0)
                return 0.0, 0.0
            return self.direction[0] * self.speed, self.direction[1] * self.turn

    def _refused(self, command, error):
        # The robot dropped the lease (stall, chassis, another controller). While a key is still held,
        # re-arm on the next tick after a short pause; releasing every key stops for good.
        self.armed = False
        self.refusals += 1
        self.diagnostics.note_refusal()
        log("REFUSED", f"{command[0]:+.3f}", f"{command[1]:+.3f}", error)
        self.status = f"REFUSED by robot x{self.refusals} - re-arming while held"
        time.sleep(0.2)

    def _stop_motion(self):
        if self.armed:
            self.robot.stop()
            self.armed = False
        self.status = "STOPPED" if not self.refusals else f"STOPPED (robot refused {self.refusals}x)"

    def _arm_for(self, target, clock_offset):
        self.robot.arm()
        self.armed = True
        current = self.target(time.monotonic() + clock_offset)
        if current == (0.0, 0.0):
            with self.lock:
                self.linear = self.angular = 0.0
            self._stop_motion()
        return current == target

    def step(self, start):
        """One control tick at time `start` (the clock of target()); loop() calls it at TICK_S."""
        clock_offset = start - time.monotonic()
        target = self.target(start)
        linear, angular = target
        with self.lock:
            self.linear = approach(self.linear, linear, ACCEL * TICK_S) if linear else 0.0
            self.angular = approach(self.angular, angular, ANGULAR_ACCEL * TICK_S) if angular else 0.0
            command = (self.linear, self.angular)
        try:
            if command == (0.0, 0.0):
                self._stop_motion()
            elif self.armed or self._arm_for(target, clock_offset):
                try:
                    self.robot.command_velocity(command[0], command[1], LEASE_S)
                    self.status = "DRIVING"
                except RuntimeError as refusal:
                    self.armed = False
                    if "not armed" in str(refusal):
                        # Re-arm after an expired lease. Check the current input after the acknowledgement.
                        self.rearms += 1
                        log("REARM", f"{command[0]:+.3f}", f"{command[1]:+.3f}")
                        try:
                            if self._arm_for(target, clock_offset):
                                self.robot.command_velocity(command[0], command[1], LEASE_S)
                                self.status = "DRIVING"
                        except RuntimeError as again:
                            self._refused(command, again)
                    else:
                        self._refused(command, refusal)
            read_started = time.monotonic()
            self.sample = self.robot.read_sensors()
            self.diagnostics.note_request(read_started, time.monotonic(), self.sample)
            s = self.sample
            log("tick", f"{command[0]:+.3f}", f"{command[1]:+.3f}", self.status.split()[0],
                f"{s.left_encoder_rad:.3f}" if s and s.left_encoder_rad is not None else "-",
                f"{s.right_encoder_rad:.3f}" if s and s.right_encoder_rad is not None else "-")
            self.error = ""
        except Exception as error:  # keep the UI alive; the robot stops on its own
            self.armed = False
            self.status = "LINK ERROR"
            self.error = f"{type(error).__name__}: {error}"[:70]
            self.diagnostics.note_error(self.error)

    def loop(self):
        while self.running:
            start = time.monotonic()
            self.step(start)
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
                if key in (27, 3):  # Esc or Ctrl-C
                    return
                if key in DIRECTIONS:
                    if teleop.status.startswith("STOPPED by") and teleop.direction == (0, 0):
                        teleop.status = "STOPPED"
                    log("press", key)
                    teleop.press(DIRECTIONS[key])
                elif key == ord("g"):
                    teleop.debug = not teleop.debug
                elif 0 < key < 128 and teleop.scale(chr(key).lower()):
                    pass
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


KITTY_ARROWS = {"A": (1, 0), "B": (-1, 0), "C": (0, -1), "D": (0, 1)}
KITTY_KEYS = {k: v for k, v in TWIST.items()}


def kitty_supported(fd):
    """Ask the terminal for kitty keyboard protocol support (CSI ? u)."""
    os.write(fd, b"\x1b[?u\x1b[c")
    reply = b""
    deadline = time.monotonic() + 0.5
    while time.monotonic() < deadline and not reply.endswith(b"c"):
        ready, _, _ = select.select([fd], [], [], 0.05)
        if ready:
            reply += os.read(fd, 64)
    return re.search(rb"\x1b\[\?\d+u", reply) is not None


def kitty_events(data):
    """Yield (name_or_code, event) from kitty-protocol input; event 1 press, 2 repeat, 3 release."""
    for match in re.finditer(rb"\x1b\[([\d:;]*)([ABCDu~])", data):
        params, final = match.group(1).decode(), match.group(2).decode()
        fields = params.split(";") if params else []
        event = 1
        if len(fields) > 1 and ":" in fields[1]:
            event = int(fields[1].split(":")[1] or 1)
        if final == "u":
            code = int(fields[0].split(":")[0]) if fields and fields[0] else 0
            mods = int(fields[1].split(":")[0] or 1) if len(fields) > 1 else 1
            if code == 99 and (mods - 1) & 4:
                code = 3  # Ctrl-C
            yield code, event
        elif final in KITTY_ARROWS:
            yield final, event


def ui_kitty(teleop, title, fd):
    worker = threading.Thread(target=teleop.loop, daemon=True)
    worker.start()
    teleop.key((0, 0), True)  # enter held-set mode
    try:
        while True:
            ready, _, _ = select.select([fd], [], [], 0.1)
            if ready:
                data = os.read(fd, 1024)
                log("input", data)
                for key, event in kitty_events(data):
                    down = event != 3  # press or repeat
                    if key in KITTY_ARROWS:
                        teleop.key(KITTY_ARROWS[key], down)
                    elif key in KITTY_KEYS:
                        teleop.key(KITTY_KEYS[key], down)
                    elif not down:
                        continue
                    elif key in (27, 3):  # Esc or Ctrl-C
                        return
                    elif key == ord("g"):
                        teleop.debug = not teleop.debug
                    elif isinstance(key, int) and 0 < key < 128 and teleop.scale(chr(key)):
                        pass
                    else:
                        teleop.halt()
                        teleop.key((0, 0), True)
            draw_plain(teleop, title)
    finally:
        teleop.halt()
        time.sleep(2 * TICK_S)
        teleop.running = False
        worker.join(timeout=1.0)


def draw_plain(teleop, title):
    sys.stdout.write("\x1b[H\x1b[2J" + "\r\n".join(status_lines(teleop, title + "  (hold/release keys)")) + "\r\n")
    sys.stdout.flush()


def _fmt(value, suffix=""):
    return "--" if value is None else f"{value:.0f}{suffix}"


def status_lines(teleop, title, debug=False):
    s = teleop.sample
    d = teleop.diagnostics.snapshot()
    lines = [
        f"OpenMBot teleop  {title}",
        "",
        f"  STATE   {teleop.status}",
        "  link    {}  rtt {} ms  sample {} ms  bat {}  rec {}".format(
            d["state"], _fmt(d["rtt_ms"]), _fmt(d["sample_age_ms"]),
            _fmt(d["battery_percent"], "%"), d["reconnects"]),
        f"  max     {teleop.speed:.2f} m/s   turn {teleop.turn:.2f} rad/s",
        f"  linear  {teleop.linear:+.2f} m/s",
        f"  turn    {teleop.angular:+.2f} rad/s",
        "",
        "  encoders  left {:+9.1f} deg   right {:+9.1f} deg".format(
            math.degrees(s.left_encoder_rad), math.degrees(s.right_encoder_rad))
        if s and s.left_encoder_rad is not None and s.right_encoder_rad is not None else "  encoders  --",
        f"  range     {s.range_m:.2f} m" if s and s.range_m is not None else "  range     --",
        "",
        "  HOLD to drive, release to stop:   u i o    (arrows too; hold several to blend)",
        "                                     j k l    k / SPACE = stop",
        "                                     m , .",
        "  q/z all faster/slower 10%   w/x linear   e/c turn   1-9,0 speed limit 1-10   g debug   Esc/Ctrl-C quit",
    ]
    if teleop.error:
        lines.append(f"  ! {teleop.error}")
    if debug:
        lines.append("")
        lines.append("  diagnostics (g to hide):")
        lines.extend(f"    {key:<18} {value}" for key, value in d.items())
    return lines


def draw(screen, teleop, title):
    screen.erase()
    lines = status_lines(teleop, title, teleop.debug)
    for row, text in enumerate(lines):
        try:
            screen.addstr(row, 0, text)
        except curses.error:
            pass
    screen.refresh()


def open_robot(args):
    """Connect as the arguments say: USB is always the Link (maintenance path), Wi-Fi follows --protocol."""
    if args.usb:
        robot = NativeRobot.connect_usb(args.usb, timeout_s=15.0, wait_for_startup=True, allow_motion=True)
        return robot, f"USB {args.usb}"
    robot = connect_robot(args.host, args.protocol, key=os.path.expanduser(args.key), timeout_s=3.0,
                          port=args.port, allow_motion=True)
    return robot, f"Wi-Fi {args.protocol} {args.host}"


def parse_args(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--host", default="10.42.0.230")
    ap.add_argument("--protocol", choices=PROTOCOLS, default="mavlink",
                    help="Wi-Fi protocol: MAVLink 2 (UDP 14550, default) or the OpenMBot Link fallback (TCP 7447)")
    ap.add_argument("--port", type=int, default=None, help="UDP 14550 (mavlink) or TCP 7447 (link)")
    ap.add_argument("--key", default="~/.config/openmbot/link.key")
    ap.add_argument("--log", help="write key events and every command/reply to this file")
    ap.add_argument("--usb", help="drive over USB instead of Wi-Fi (resets the CyberPi on open)")
    return ap.parse_args(argv)


def main(argv=None):
    args = parse_args(argv)
    if curses is None:
        raise SystemExit("Terminal teleop requires a Unix terminal. Use scripts/teleop_web.py for browser controls.")
    import termios
    import tty

    robot, title = open_robot(args)
    with robot:
        global LOG
        if args.log:
            LOG = open(args.log, "w")
        diagnostics = LinkDiagnostics(robot, host=title)
        diagnostics.note_connected()  # connect_usb/connect_tcp already returned
        teleop = Teleop(robot, diagnostics)
        fd = sys.stdin.fileno()
        saved = termios.tcgetattr(fd)
        kitty = False
        try:
            tty.setraw(fd)
            kitty = kitty_supported(fd)
            log("kitty", kitty)
            if kitty:
                os.write(fd, b"\x1b[>11u\x1b[?25l")  # report press/repeat/release for all keys
        finally:
            if not kitty:
                termios.tcsetattr(fd, termios.TCSADRAIN, saved)
        if kitty:
            try:
                ui_kitty(teleop, title, fd)
            finally:
                os.write(fd, b"\x1b[<u\x1b[?25h\x1b[2J\x1b[H")
                termios.tcsetattr(fd, termios.TCSADRAIN, saved)
        else:
            curses.wrapper(ui, teleop, title)
        try:
            robot.stop()
        except Exception:
            pass
    print("teleop ended; robot stopped")


if __name__ == "__main__":
    main()
