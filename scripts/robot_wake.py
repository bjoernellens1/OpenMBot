#!/usr/bin/env python3
"""Host side of the OpenMBot check-in protocol (docs/CHECKIN.md).

A robot in deep sleep wakes on a timer, joins Wi-Fi and sends a HEARTBEAT with
system_status STANDBY plus STATUSTEXT "checkin <boot count> <battery mV>", then listens
for 3 s. This tool listens for those, and with --wake answers with the stay-awake command
(COMMAND_LONG MAV_CMD_USER_1 = 31010, param1 = seconds) and waits for the COMMAND_ACK.

Only one process can bind UDP 14550. Stop scripts/mavlink_monitor.py (or QGroundControl)
first, or run one of them on another --port / --listen and forward from there.
"""

from __future__ import annotations

import argparse
import re
import sys
import time

from pymavlink import mavutil
from pymavlink.dialects.v20 import common as mavlink2

GCS_SYS_ID = 255
GCS_COMP_ID = 190
STAY_AWAKE = 31010  # MAV_CMD_USER_1
CHECKIN_RE = re.compile(r"^checkin (\d+) (-?\d+)")


def parse_checkin(text):
    """Returns (boot_count, battery_mv) for a "checkin N MV" status text, else None."""
    match = CHECKIN_RE.match(text.rstrip("\x00 "))
    return (int(match.group(1)), int(match.group(2))) if match else None


def _state(msg) -> str:
    try:
        return mavlink2.enums["MAV_STATE"][msg.system_status].name.replace("MAV_STATE_", "")
    except KeyError:
        return str(msg.system_status)


def send_wake(mav, seconds: float) -> None:
    mav.mav.command_long_send(mav.target_system or 1, mav.target_component or 1, STAY_AWAKE, 0,
                              float(seconds), 0, 0, 0, 0, 0, 0)


def run(args, out=sys.stdout):
    """Returns 0 on success, 1 when --wake was not acknowledged in time, 2 on timeout without a robot."""
    mav = mavutil.mavlink_connection(f"udpin:{args.bind}:{args.port}",
                                     source_system=GCS_SYS_ID, source_component=GCS_COMP_ID)
    start = time.monotonic()
    deadline = None if args.timeout is None else start + args.timeout
    wake = args.wake is not None
    sent_at = None
    last_state = None
    robot_seen = False
    ack_wait = 5.0
    try:
        while True:
            now = time.monotonic()
            if deadline is not None and now >= deadline:
                print("timeout", file=out, flush=True)
                return 1 if wake and robot_seen else 2
            if sent_at is not None and now - sent_at > ack_wait:
                print("no COMMAND_ACK", file=out, flush=True)
                return 1
            msg = mav.recv_match(blocking=True, timeout=0.2)
            if msg is None or msg.get_srcSystem() == GCS_SYS_ID:
                continue
            kind = msg.get_type()
            if kind == "HEARTBEAT":
                robot_seen = True
                state = _state(msg)
                last_state = state
                if not args.watch or args.verbose:
                    print(f"{time.strftime('%H:%M:%S')} heartbeat sys={msg.get_srcSystem()} state={state}",
                          file=out, flush=True)
                if wake and sent_at is None and state == "ACTIVE":
                    mav.target_system, mav.target_component = msg.get_srcSystem(), msg.get_srcComponent()
                    send_wake(mav, args.wake)  # robot is awake already: hold it
                    sent_at = time.monotonic()
            elif kind == "STATUSTEXT":
                info = parse_checkin(msg.text)
                if info is None:
                    continue
                robot_seen = True
                print(f"{time.strftime('%H:%M:%S')} check-in boot={info[0]} battery={info[1]} mV",
                      file=out, flush=True)
                if wake and sent_at is None:
                    mav.target_system, mav.target_component = msg.get_srcSystem(), msg.get_srcComponent()
                    send_wake(mav, args.wake)
                    sent_at = time.monotonic()
            elif kind == "COMMAND_ACK" and msg.command == STAY_AWAKE and sent_at is not None:
                result = mavlink2.enums["MAV_RESULT"][msg.result].name.replace("MAV_RESULT_", "")
                print(f"ack {result}: robot stays awake for {msg.result_param2} s "
                      f"(last state {last_state})", file=out, flush=True)
                return 0 if msg.result == mavlink2.MAV_RESULT_ACCEPTED else 1
    finally:
        mav.close()


def build_parser():
    p = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    p.add_argument("--wake", nargs="?", type=float, const=600.0, default=None, metavar="SECONDS",
                   help="answer the next check-in (or an awake robot) with the stay-awake command (default 600 s)")
    p.add_argument("--watch", action="store_true", help="print only check-ins (time, boot count, battery)")
    p.add_argument("--verbose", action="store_true", help="with --watch also print heartbeats")
    p.add_argument("--port", type=int, default=14550, help="UDP port to bind (default 14550; one process only)")
    p.add_argument("--bind", default="0.0.0.0", help="local address to bind (default 0.0.0.0)")
    p.add_argument("--timeout", type=float, default=None, help="give up after this many seconds")
    return p


def main(argv=None):
    args = build_parser().parse_args(argv)
    try:
        return run(args)
    except KeyboardInterrupt:
        return 0


if __name__ == "__main__":
    sys.exit(main())
