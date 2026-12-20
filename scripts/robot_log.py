#!/usr/bin/env python3
"""Print the robot's event log live over Wi-Fi (no USB needed): every STATUSTEXT the robot sends (boot and POST
stages, errors and warnings from the event ring, power transitions) plus the internal-RAM metric.

    python3 scripts/robot_log.py ROBOT_HOST [--port 14550] [--seconds N] [--errors] [--no-mem]

Talks a 1 Hz GCS heartbeat so the robot treats this host as its peer; the firmware then replays the whole ring of
the last 16 events, so a host that connects late still sees what happened at boot (docs/STATUS.md "Visibility").
--errors keeps warnings and errors only (severity 0..4). The RAM line comes from NAMED_VALUE_INT om_iram (largest
free internal block) and om_ifree (internal free), 1 Hz, printed when they change by more than 256 bytes.
"""
import argparse
import socket
import sys
import time

SEVERITY = ("EMERG", "ALERT", "CRIT", "ERROR", "WARN", "NOTICE", "INFO", "DEBUG")
TARGET_LARGEST_BYTES = 40960  # docs/MEMORY.md


def format_text(severity, text, stamp=None):
    return "%s %-5s %s" % (stamp or time.strftime("%H:%M:%S"), SEVERITY[severity] if 0 <= severity < 8 else str(severity), text)


def format_mem(largest, free, stamp=None):
    flag = "" if largest >= TARGET_LARGEST_BYTES else "  (below the %d B target)" % TARGET_LARGEST_BYTES
    return "%s MEM   internal largest block %d B, free %d B%s" % (stamp or time.strftime("%H:%M:%S"), largest, free, flag)


def decode(message):
    """('text', severity, text) / ('mem', name, value) / None for one parsed MAVLink message."""
    kind = message.get_type()
    if kind == "STATUSTEXT":
        return ("text", int(message.severity), str(message.text).rstrip("\x00"))
    if kind == "NAMED_VALUE_INT":
        name = message.name if isinstance(message.name, str) else bytes(message.name).decode(errors="ignore")
        name = name.rstrip("\x00")
        if name in ("om_iram", "om_ifree"):
            return ("mem", name, int(message.value))
    return None


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument("host")
    parser.add_argument("--port", type=int, default=14550)
    parser.add_argument("--seconds", type=float, default=0.0)
    parser.add_argument("--errors", action="store_true", help="only warnings and errors")
    parser.add_argument("--no-mem", action="store_true", help="do not print the RAM metric")
    args = parser.parse_args(argv)
    from pymavlink.dialects.v20 import common

    gcs = common.MAVLink(None, srcSystem=255, srcComponent=190)
    parser_common = common.MAVLink(None)
    parser_common.robust_parsing = True
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind(("0.0.0.0", 0))
    sock.settimeout(0.25)
    next_beat, end = 0.0, time.monotonic() + args.seconds if args.seconds else None
    seen_text, mem, printed = set(), {}, None
    try:
        while end is None or time.monotonic() < end:
            if time.monotonic() >= next_beat:
                next_beat = time.monotonic() + 1.0
                beat = gcs.heartbeat_encode(common.MAV_TYPE_GCS, common.MAV_AUTOPILOT_INVALID, 0, 0, common.MAV_STATE_ACTIVE)
                sock.sendto(beat.pack(gcs), (args.host, args.port))
            try:
                data, _ = sock.recvfrom(2048)
            except socket.timeout:
                continue
            for message in parser_common.parse_buffer(data) or []:
                item = decode(message)
                if item is None:
                    continue
                if item[0] == "text":
                    if args.errors and item[1] > 4:
                        continue
                    print(format_text(item[1], item[2]), flush=True)
                elif not args.no_mem:
                    mem[item[1]] = item[2]
                    if "om_iram" in mem and "om_ifree" in mem and (printed is None or any(
                            abs(mem[k] - printed[k]) > 256 for k in mem)):
                        printed = dict(mem)
                        print(format_mem(mem["om_iram"], mem["om_ifree"]), flush=True)
    except KeyboardInterrupt:
        pass
    finally:
        sock.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
