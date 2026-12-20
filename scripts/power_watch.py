#!/usr/bin/env python3
"""Watch the robot's power-state model over MAVLink (Wi-Fi only, no USB needed).

    python3 scripts/power_watch.py ROBOT_HOST [--port 14550] [--raw] [--json] [--log FILE] [--seconds N]

Sends a 1 Hz GCS heartbeat (the robot streams telemetry to whoever talks to it) and prints every change of the
OPENMBOT_POWER message (docs/POWER.md "Power state") plus the robot's "power:" STATUSTEXT transitions: operating
state, supply, chassis switch, USB (none / USB power / computer), battery V, % and trend, the evidence and
conflicts, and with --raw the raw shield getters (117, 118, 119, 120, 121, 123 bytes), the chassis-sense mV and the
battery voltage. The meaning of getters 119/120/121/123 is NOT confirmed: use --log to record every state you can
produce (chassis on + USB unplugged, charging to full, low battery) next to what you did, then read the raw columns.
"""
import argparse
import json
import socket
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from openmbot import power_state  # noqa: E402


def decode_datagram(datagram, private, common):
    """Yield ('power', dict) / ('text', str) for the power-related messages of one datagram."""
    if len(datagram) < 10 or datagram[0] != 0xFD:
        return
    msgid = datagram[7] | datagram[8] << 8 | datagram[9] << 16
    if msgid == 42220:
        for message in private.parse_buffer(datagram) or []:
            if message.get_type() == "OPENMBOT_POWER":
                yield "power", power_state.decode(message)
    elif msgid == 253:  # STATUSTEXT
        for message in common.parse_buffer(datagram) or []:
            if message.get_type() == "STATUSTEXT" and message.text.startswith("power:"):
                yield "text", message.text


def raw_line(power):
    raw = power["raw"]
    getters = " ".join(f"{name}={'--' if value is None else value}" for name, value in raw.items())
    return (f"    raw: {getters} | chassis_mv={power['chassis_mv']} battery_mv={power['battery_mv']} "
            f"usb_link_age_s={power['usb_link_age_s']}")


def format_power(power, raw=False):
    lines = [f"{time.strftime('%H:%M:%S')} {power_state.summary(power)}"]
    lines.append(f"    evidence: {','.join(power['evidence_names']) or '-'}"
                 + (f" | CONFLICTS: {','.join(power['conflict_names'])}" if power["conflicts"] else ""))
    if power["motion_block"]:
        lines.append(f"    motion refused: {power['motion_block']}")
    if raw:
        lines.append(raw_line(power))
    return "\n".join(lines)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument("host")
    parser.add_argument("--port", type=int, default=14550)
    parser.add_argument("--raw", action="store_true", help="print the raw shield getters on every change")
    parser.add_argument("--json", action="store_true", help="one JSON object per line instead of text")
    parser.add_argument("--log", help="append every power message as a JSON line to this file")
    parser.add_argument("--seconds", type=float, default=0.0, help="stop after this long (default: until Ctrl-C)")
    args = parser.parse_args(argv)
    from pymavlink.dialects.v20 import common
    from openmbot import mavlink_openmbot
    gcs = common.MAVLink(None, srcSystem=255, srcComponent=190)
    gcs.robust_parsing = True
    private = mavlink_openmbot.MAVLink(None)
    private.robust_parsing = True
    parse_common = common.MAVLink(None)
    parse_common.robust_parsing = True
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind(("0.0.0.0", 0))
    sock.settimeout(0.25)
    log = open(args.log, "a", encoding="utf-8") if args.log else None
    last_key, next_beat, end = None, 0.0, time.monotonic() + args.seconds if args.seconds else None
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
            for kind, value in decode_datagram(data, private, parse_common):
                if kind == "text":
                    print(json.dumps({"statustext": value}) if args.json else f"{time.strftime('%H:%M:%S')} {value}")
                    continue
                key = json.dumps({k: v for k, v in value.items() if k not in ("time_boot_ms",)}, sort_keys=True)
                if key == last_key:
                    continue
                last_key = key
                print(json.dumps(value) if args.json else format_power(value, args.raw), flush=True)
                if log is not None:
                    log.write(json.dumps({"host_time": time.time(), **value}) + "\n")
                    log.flush()
    except KeyboardInterrupt:
        pass
    finally:
        sock.close()
        if log is not None:
            log.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
