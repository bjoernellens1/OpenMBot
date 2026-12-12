"""Exercise the memory-only command latch over a disposable QEMU guest."""

import argparse
from concurrent.futures import ThreadPoolExecutor
from contextlib import ExitStack
import json
from pathlib import Path
from select import select
import struct
import subprocess
from time import monotonic, sleep

from openmbot import link
from scripts.probe_link_qemu import Probe, connect, enter_maintenance
from scripts.qemu_latch_monitor import LatchMonitor
from scripts.virtual_wheel_projection import WheelProjection


def _read_state(probe, report, stage, active=0, expirations=0):
    actual = struct.unpack("<II", probe.request(link.STATUS))
    if actual != (active, expirations):
        raise RuntimeError(f"{stage}: expected {(active, expirations)}, received {actual}")
    report["states"].append({
        "stage": stage, "active_generation": actual[0], "expiration_count": actual[1],
    })


def _drive(ms):
    return b"D" + struct.pack("<H", ms)


def _require_quiet(stage, *streams):
    if select(streams, (), (), 0.1)[0]:
        raise RuntimeError(f"unexpected UART traffic during {stage}")


def _latch_address(elf):
    result = subprocess.run(
        ["readelf", "-sW", elf.resolve()], capture_output=True, text=True, check=True, timeout=5,
    )
    symbols = [line.split() for line in result.stdout.splitlines()]
    addresses = {
        int(fields[1], 16) for fields in symbols
        if len(fields) == 8 and fields[-1] == "active_generation"
        and fields[2:4] == ["4", "OBJECT"] and fields[6] != "UND"
    }
    if len(addresses) != 1:
        raise ValueError("the guest ELF must contain one 32-bit active_generation symbol")
    return addresses.pop()


def _active_projection(monitor, address, command):
    generation = monitor.read_generation(address)
    if generation != command:
        raise RuntimeError("the monitor did not observe the accepted generation")
    projection = WheelProjection()
    initial = projection.observe(generation, monotonic())
    if min(initial.left_wheel_rad_s, initial.right_wheel_rad_s) <= 0:
        raise RuntimeError("the active generation did not move the virtual wheels")
    return projection


def _observe_stop(projection, monitor, address, command, held=None):
    deadline = monotonic() + 1
    while monotonic() < deadline:
        generation = monitor.read_generation(address)
        if generation not in (0, command):
            raise RuntimeError("the active generation changed before expiry")
        observed = projection.observe(generation, monotonic())
        if generation == 0:
            if held is not None and held.done():
                raise RuntimeError("the monitor first observed expiry after the hold reply")
            return observed
        sleep(0.005)
    raise RuntimeError("the virtual wheels never observed expiry")


def _stationary_report(projection, monitor, address, stopped):
    later = projection.observe(monitor.read_generation(address), monotonic())
    angles = stopped.left_encoder_rad, stopped.right_encoder_rad
    if (stopped.x_m <= 0 or min(angles) <= 0
            or (stopped.left_wheel_rad_s, stopped.right_wheel_rad_s) != (0, 0)
            or (later.left_wheel_rad_s, later.right_wheel_rad_s) != (0, 0)
            or later.x_m != stopped.x_m
            or (later.left_encoder_rad, later.right_encoder_rad) != angles):
        raise RuntimeError("virtual wheel motion did not stop at native expiry")
    return {
        "distance_at_stop_m": stopped.x_m,
        "encoder_angles_at_stop_rad": list(angles),
        "wheel_rates_at_stop_rad_s": [stopped.left_wheel_rad_s, stopped.right_wheel_rad_s],
        "stationary_on_follow_up": True,
    }


def _hold_and_project(probe, request, command, monitor, address, report):
    projection = _active_projection(monitor, address, command)
    with ThreadPoolExecutor(max_workers=1) as pool:
        held = pool.submit(probe.request, link.PING, request)
        stopped = _observe_stop(projection, monitor, address, command, held=held)
        response = held.result(timeout=2)
    report["virtual_wheels"] = _stationary_report(projection, monitor, address, stopped)
    report["virtual_wheels"]["stop_observed_before_hold_reply"] = True
    return response


def run(console_path, bus_path, report, *, monitor_path=None, elf=None):
    address = _latch_address(elf) if elf is not None else None
    with ExitStack() as connections:
        uart0 = connections.enter_context(ExitStack())
        probe = Probe(uart0.enter_context(connect(console_path)))
        bus = connections.enter_context(connect(bus_path))
        monitor = connections.enter_context(LatchMonitor(monitor_path)) if monitor_path is not None else None
        probe.wait_for(link.STARTUP_DELIMITERS)
        report["micropython_version"] = probe.hello()
        _read_state(probe, report, "cold boot")
        probe.ping(_drive(300))
        _read_state(probe, report, "unarmed command")

        probe.ping(b"A")
        for invalid in (b"D", _drive(0), _drive(501)):
            probe.ping(invalid)
        _read_state(probe, report, "invalid command lifetimes")
        damaged = bytearray(link.encode(link.PING, probe.session, probe.sequence + 1, _drive(300)))
        damaged[-2] = (damaged[-2] ^ 1) or 2
        probe.wire.sendall(damaged)
        _require_quiet("damaged command frame", probe.wire, bus)
        _read_state(probe, report, "damaged command leaves latch idle")

        probe.ping(_drive(300))
        command = probe.sequence
        _read_state(probe, report, "command accepted", active=command)
        probe.ping(_drive(500))
        _read_state(probe, report, "active command cannot be renewed", active=command)
        hold_request = b"H" + struct.pack("<H", 420)
        if monitor is None:
            response = probe.request(link.PING, hold_request)
        else:
            response = _hold_and_project(probe, hold_request, command, monitor, address, report)
        start, end, active_before, count_before, active_after, count_after = struct.unpack("<QQIIII", response)
        state_changes = (active_before, count_before, active_after, count_after)
        if end - start < 420_000 or state_changes != (command, 0, 0, 1):
            raise RuntimeError("native latch did not expire while the MicroPython scheduler was held")
        report["held_scheduler"] = {
            "held_us": end - start,
            "active_at_start": active_before,
            "expirations_at_start": count_before,
            "active_at_end": active_after,
            "expirations_at_end": count_after,
        }
        _read_state(probe, report, "after scheduler resumed", expirations=1)

        probe.wire.sendall(link.encode(link.PING, probe.session, command, _drive(300)))
        _require_quiet("duplicate command", probe.wire, bus)
        _read_state(probe, report, "expired request replay", expirations=1)

        probe.ping(b"A")
        probe.ping(_drive(500))
        _read_state(probe, report, "before explicit stop", active=probe.sequence, expirations=1)
        probe.ping(b"X")
        _read_state(probe, report, "explicit stop", expirations=1)
        probe.ping(_drive(500))
        _read_state(probe, report, "stopped session is disarmed", expirations=1)

        probe.ping(b"A")
        probe.ping(_drive(300))
        detached_command = probe.sequence
        _read_state(probe, report, "active before detaching", active=detached_command, expirations=1)
        if monitor is not None:
            detached_projection = _active_projection(monitor, address, detached_command)
        retired_session, retired_sequence = probe.session, probe.sequence + 1
        uart0.close()
        if monitor is None:
            sleep(0.35)
        else:
            detached_stop = _observe_stop(detached_projection, monitor, address, detached_command)
        _require_quiet("host detached", bus)

        probe = Probe(uart0.enter_context(connect(console_path)))
        probe.session = retired_session
        probe.hello(resync=True)
        _read_state(probe, report, "expired while detached", expirations=2)
        probe.ping(_drive(500))
        _read_state(probe, report, "fresh session is disarmed", expirations=2)
        probe.ping(b"A")
        probe.wire.sendall(link.encode(link.PING, retired_session, retired_sequence, _drive(500)))
        _require_quiet("retired session", probe.wire, bus)
        _read_state(probe, report, "retired session request", expirations=2)
        if monitor is not None:
            report["virtual_wheels_detached"] = _stationary_report(detached_projection, monitor, address, detached_stop)

        probe.ping(_drive(500))
        _read_state(probe, report, "fresh command", active=probe.sequence, expirations=2)
        probe.hello()
        _read_state(probe, report, "HELLO cancels an active command", expirations=2)
        probe.ping(_drive(500))
        _read_state(probe, report, "replacement session is disarmed", expirations=2)
        probe.ping(b"A")
        probe.ping(_drive(500))
        _read_state(probe, report, "active before maintenance", active=probe.sequence, expirations=2)
        enter_maintenance(probe, report)
        probe.wire.sendall(b"print(__import__('native_timer_latch').state())\r")
        output = probe.wait_for(b">>> ")
        if b"\r\n(0, 2)\r\n" not in output:
            raise RuntimeError("maintenance did not cancel the active latch")
        _require_quiet("entire command latch witness", bus)
        report["maintenance_stopped_latch"] = True
        report["uart2_quiet"] = True


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("uart0", help="Unix socket of the QEMU console with the fixture staged")
    parser.add_argument("uart2", help="Unix socket of the QEMU peripheral bus for quiet monitoring")
    parser.add_argument("--monitor", help="QEMU HMP Unix socket for the virtual wheel projection")
    parser.add_argument("--elf", type=Path, help="matching guest ELF with the native latch symbol")
    args = parser.parse_args()
    report = {"passed": False, "states": []}
    try:
        endpoints = {args.uart0, args.uart2, args.monitor}
        if len(endpoints) != 3:
            raise ValueError("UART0, UART2 and monitor require distinct QEMU sockets")
        if (args.monitor is None) != (args.elf is None):
            raise ValueError("--monitor and --elf must be provided together")
        run(args.uart0, args.uart2, report, monitor_path=args.monitor, elf=args.elf)
        report["passed"] = True
    except (OSError, RuntimeError, ValueError, struct.error, subprocess.SubprocessError) as error:
        report["error"] = str(error)
    print(json.dumps(report, indent=2))
    return 0 if report["passed"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
