#!/usr/bin/env python3
"""Measure round trips through an installed CyberPi MicroPython maintenance console."""

import argparse
import json
from math import ceil
import secrets
from statistics import median
from time import monotonic, sleep


BAUD = 115200
PROMPT = b">>>"
HOTSPOT_MARKER = b"SoftAP up"
CAPTURE_LIMIT = 32_768


def read_console(port, seconds, *, until_prompt=False):
    deadline = monotonic() + seconds
    data = bytearray()
    while monotonic() < deadline and len(data) < CAPTURE_LIMIT:
        data.extend(port.read(max(1, min(256, port.in_waiting))))
        if until_prompt and data.rstrip().endswith(PROMPT):
            break
    return bytes(data)


def reboot(port):
    port.rts = True
    try:
        sleep(0.15)
        port.reset_input_buffer()
    finally:
        port.rts = False


def enter_maintenance(port):
    reboot(port)
    boot = bytearray(read_console(port, 0.65, until_prompt=True))
    for _ in range(7):
        if boot.rstrip().endswith(PROMPT):
            break
        port.write(b"\x03")
        port.flush()
        boot.extend(read_console(port, 0.4, until_prompt=True))
    return bytes(boot)


def describe_output(output):
    return {
        "received_bytes": len(output),
        "non_text_bytes": sum(b < 32 or b >= 127 for b in output if b not in (9, 10, 13)),
    }


def probe(port, requests):
    boot = enter_maintenance(port)
    ready = boot.rstrip().endswith(PROMPT)
    result = {
        "startup": describe_output(boot),
        "prompt": ready,
        "attempted": 0,
        "valid": 0,
        "unexpected": 0,
        "timeouts": 0,
    }
    if not ready:
        return result

    latencies = []
    for _ in range(requests):
        tag = "openmbot_" + secrets.token_hex(8)
        port.reset_input_buffer()
        start = monotonic()
        port.write(f"print('{tag}')\r".encode("ascii"))
        port.flush()
        result["attempted"] += 1
        reply = read_console(port, 0.85, until_prompt=True)
        if not reply.rstrip().endswith(PROMPT):
            result["timeouts"] += 1
            break
        if tag.encode("ascii") in reply.splitlines():
            latencies.append((monotonic() - start) * 1000)
        else:
            result["unexpected"] += 1

    result["valid"] = len(latencies)
    if latencies:
        result["median_ms"] = round(median(latencies), 2)
        result["p95_ms"] = round(sorted(latencies)[ceil(0.95 * len(latencies)) - 1], 2)
    return result


def run_bench(port, cycles, requests, report):
    try:
        for _ in range(cycles):
            report["cycles"].append(probe(port, requests))
    finally:
        reboot(port)
        startup = read_console(port, 12)
        report["normal_boot"] = {
            **describe_output(startup),
            "hotspot_reported": HOTSPOT_MARKER in startup,
        }


def positive_int(value):
    number = int(value)
    if number < 1:
        raise argparse.ArgumentTypeError("must be positive")
    return number


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("port", help="USB serial port of the idle CyberPi")
    parser.add_argument("--chassis-power", choices=("on", "off", "unknown"), default="unknown",
                        help="chassis switch position reported by the operator")
    parser.add_argument("--cycles", type=positive_int, default=3)
    parser.add_argument("--requests", type=positive_int, default=100, help="requests per cycle")
    args = parser.parse_args()

    try:
        import serial
    except ImportError:
        parser.exit(2, "Install pySerial 3.5 to use the USB bench tool.\n")

    report = {
        "baud": BAUD,
        "chassis_power_reported": args.chassis_power,
        "cycles_requested": args.cycles,
        "requests_per_cycle": args.requests,
        "cycles": [],
    }
    port = serial.Serial(baudrate=BAUD, timeout=0.035, write_timeout=1, exclusive=True)
    port.port = args.port
    port.dtr = False
    port.rts = False
    try:
        with port:
            run_bench(port, args.cycles, args.requests, report)
    except (OSError, ValueError) as error:
        report["serial_error"] = type(error).__name__
    except KeyboardInterrupt:
        report["interrupted"] = True

    report["passed"] = (
        "normal_boot" in report
        and "serial_error" not in report
        and "interrupted" not in report
        and len(report["cycles"]) == args.cycles
        and all(cycle["valid"] == args.requests for cycle in report["cycles"])
    )
    print(json.dumps(report, indent=2))
    if "interrupted" in report:
        return 130
    return 0 if report["passed"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
