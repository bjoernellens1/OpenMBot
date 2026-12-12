"""Verify read-only mBuild on OpenMBot's virtual UART2 peer."""

import argparse
from concurrent.futures import ThreadPoolExecutor
from contextlib import ExitStack, contextmanager, suppress
from dataclasses import asdict, replace
import hashlib
import json
import math
from pathlib import Path
from select import select
import shutil
import socket
import struct
import subprocess
from tempfile import TemporaryDirectory
from time import monotonic, sleep

from openmbot import NativeRobot, link
from openmbot.sim import Robot, Room
from openmbot.virtual_mbuild import Mbot2Peer, StarterShield
from scripts.probe_link_qemu import Probe, enter_maintenance, reconnect, run_traffic


_FLASH_SIZE = 8 * 1024 * 1024
_TIMEOUT_S = 8
_QUIET_S = 0.1
_CONSOLE_LIMIT = 65536
_MAX_TELEMETRY_SAMPLES = 4000
_MAX_SOAK_PINGS = 10_000
_BATTERY_REQUEST = bytes.fromhex("f00167077968f7")
_ENCODER_REQUESTS = (bytes.fromhex("f00167071a010af7"), bytes.fromhex("f00167071a020bf7"))
_RANGE_REQUEST = bytes.fromhex("f001630f0174f7")


@contextmanager
def _connect_uart(path, process):
    deadline = monotonic() + _TIMEOUT_S
    with socket.socket(socket.AF_UNIX) as peer:
        while process.poll() is None and monotonic() < deadline:
            try:
                peer.connect(str(path))
            except (FileNotFoundError, ConnectionRefusedError):
                sleep(0.05)
            else:
                peer.settimeout(_TIMEOUT_S)
                yield peer
                return
    raise RuntimeError(f"QEMU did not open {path.name}")


def _read_console(peer, marker, stage):
    deadline = monotonic() + _TIMEOUT_S
    output = bytearray()
    while len(output) < _CONSOLE_LIMIT:
        remaining = deadline - monotonic()
        if remaining <= 0:
            break
        peer.settimeout(remaining)
        try:
            chunk = peer.recv(4096)
        except TimeoutError:
            break
        if not chunk:
            break
        output.extend(chunk)
        if output.endswith(marker):
            return bytes(output)
    raise RuntimeError(f"guest console did not complete {stage}")


def _send_program(console, program):
    # Pace raw REPL input to stay within the emulated UART receiver's buffer.
    content = program.encode()
    for offset in range(0, len(content), 16):
        console.sendall(content[offset:offset + 16])
        sleep(0.012)
    console.sendall(b"\x04")


def _read_program(console, stage):
    response = _read_console(console, b"\x04>", stage)
    if not (response.startswith(b"OK") and response.endswith(b"\x04\x04>")):
        raise RuntimeError(f"guest program failed during {stage}")
    return response[2:-3].decode("ascii").strip()


def _reply_on_bus(bus, shield, expected_request, *, corrupt_checksum=False, silent=False,
                  fragmented=False, truncated=False):
    request = bytearray()
    reply = bytearray()
    while len(request) < len(expected_request):
        chunk = bus.recv(min(3, len(expected_request) - len(request)))
        if not chunk:
            raise RuntimeError("guest UART2 closed during a request")
        request.extend(chunk)
        reply.extend(shield.feed(chunk))
    if request != expected_request or not reply:
        raise RuntimeError("unexpected mBuild request on UART2")
    if corrupt_checksum:
        reply[-2] ^= 1
    if silent:
        return
    if fragmented:
        bus.sendall(reply[:4])
        sleep(0.005)
        del reply[:4]
    bus.sendall(reply[:-1] if truncated else reply)


def _exchange(console, bus, shield, expression, expected_request, expected_value,
              *, corrupt_checksum=False):
    _send_program(console, f"print({expression})\n")
    _reply_on_bus(bus, shield, expected_request, corrupt_checksum=corrupt_checksum)
    value = json.loads(_read_program(console, expression))
    if value != expected_value:
        raise RuntimeError(f"unexpected firmware reply for {expression}")
    return value


def _probe(console, bus, report):
    robot = Robot()
    shield = StarterShield(robot)
    console.sendall(b"\x01")
    _read_console(console, b"CTRL-B to exit\r\n>", "raw REPL entry")
    _send_program(console, """import sys
from makeblock.mbuild import engine
from makeblock.mbuild.transport import UARTTransport
from makeblock.board import cyberpi
assert cyberpi.MBUILD_UART_ID == 2
shield = engine.Device(0x6707, UARTTransport(timeout=1000), block=1)
print("%d.%d.%d" % sys.implementation.version[:3])
""")
    report["micropython_version"] = _read_program(console, "driver setup")
    report["uart"] = 2
    exchanges = report["exchanges"]
    battery_call = 'shield.call("power_get_battery_level", read_size=8)'
    for sample, corrupt, expected in (("bad_checksum", True, 0), ("valid", False, 48)):
        value = _exchange(console, bus, shield, battery_call, _BATTERY_REQUEST, [expected],
                          corrupt_checksum=corrupt)
        exchanges.append({"query": "battery_percent", "sample": sample, "value": value[0]})

    for sample, angles in (("at_rest", (0, 0)), ("after_turn", (-60, 60))):
        if sample == "after_turn":
            robot.drive(0.0, math.pi / 6, 1.0)
        for port, (request, angle) in enumerate(zip(_ENCODER_REQUESTS, angles), start=1):
            expression = f'shield.call("encoder_motor_get_positon", {port}, read_size=13)'
            value = _exchange(console, bus, shield, expression, request, [port - 1, angle])
            exchanges.append({"query": "encoder_degrees", "sample": sample,
                              "port": port, "value": value[1]})


def _require_quiet(stage, **streams):
    readable, _, _ = select(tuple(streams.values()), (), (), _QUIET_S)
    if readable:
        names = ", ".join(name for name, stream in streams.items() if stream in readable)
        raise RuntimeError(f"unexpected activity on {names} during {stage}")


def _check_readonly_reconnect(probe, bus, reopen_console, robot, report):
    initial = robot.read()
    before = probe.status()["ticks_ms"]
    if probe.pending:
        raise RuntimeError("unexpected buffered UART0 traffic before host idle")
    _require_quiet("host idle", UART0=probe.wire, UART2=bus)
    probe.wire.sendall(link.encode(0x7F, probe.session, probe.sequence + 1))
    _require_quiet("unsupported operation", UART0=probe.wire, UART2=bus)
    probe.wire.close()
    _require_quiet("host detached", UART2=bus)

    capabilities, stale_session = probe.capabilities, probe.session
    probe = Probe(reopen_console())
    probe.session = stale_session
    if probe.hello() != report["micropython_version"] or probe.capabilities != capabilities:
        raise RuntimeError("guest Link version or capabilities changed after reconnect")
    after = probe.status()["ticks_ms"]
    if after <= before:
        raise RuntimeError("guest Link ticks did not advance across reconnect")
    if probe.pending:
        raise RuntimeError("unexpected buffered UART0 traffic after reconnect")
    _require_quiet("fresh HELLO", UART0=probe.wire, UART2=bus)

    robot.advance(_QUIET_S * 4)
    if replace(robot.read(), time_s=initial.time_s) != initial:
        raise RuntimeError("virtual robot state changed during read-only reconnect")
    report["readonly_reconnect"] = {
        "quiet_window_s": _QUIET_S,
        "uart2_quiet_during": ["host_idle", "unsupported_operation", "host_detached", "fresh_hello"],
        "unsupported_operation_had_no_reply": True,
        "previous_ticks_ms": before,
        "new_ticks_ms": after,
        "virtual_robot_stationary": True,
    }
    return probe


def _start_link_probe(console, report):
    probe = Probe(console)
    report["uart"] = 2
    probe.wait_for(link.STARTUP_DELIMITERS)
    report["micropython_version"] = probe.hello()
    report["capabilities"] = probe.capabilities
    required = link.BATTERY_STATE | link.ENCODER_STATE | link.RANGE_STATE
    if (probe.capabilities & required) != required:
        raise RuntimeError("guest Link service is missing an mBot2 telemetry capability")
    return probe


def _probe_link(console, bus, reopen_console, report):
    robot = Robot(room=Room(max_x_m=1.5))
    shield = Mbot2Peer(robot)
    samples = (
        ("at_rest", 0, 0),
        ("after_turn", -60, 60),
        ("corrupt_right", -60, None),
        ("recovered", -60, 60),
    )
    range_samples = (
        ("initial", 1.5, (0.0, -math.pi / 6, 1.0)),
        ("nearer", 0.9, (0.2, 0.0, 3.0)),
        ("no_echo", None, (0.0, math.pi, 1.0)),
        ("echo_restored", 0.9, (0.0, math.pi, 1.0)),
        ("bad_checksum", None, None),
        ("no_reply", None, None),
        ("recovered", 0.9, None),
    )

    def serve_shield():
        _reply_on_bus(bus, shield, _BATTERY_REQUEST)
        for sample, _, _ in samples:
            left, right = _ENCODER_REQUESTS
            _reply_on_bus(bus, shield, left)
            _reply_on_bus(bus, shield, right, corrupt_checksum=sample == "corrupt_right")
        for sample, _, _ in range_samples:
            _reply_on_bus(
                bus, shield, _RANGE_REQUEST,
                corrupt_checksum=sample == "bad_checksum", silent=sample == "no_reply",
                fragmented=sample == "nearer",
            )

    probe = _start_link_probe(console, report)
    probe = _check_readonly_reconnect(probe, bus, reopen_console, robot, report)

    with ThreadPoolExecutor(max_workers=1) as pool:
        peer = pool.submit(serve_shield)
        try:
            battery = probe.battery_state()
            if battery["battery_percent"] != 48:
                raise RuntimeError("unexpected battery percentage through Link")
            report["exchanges"].append({"query": "battery_percent", **battery})
            for sample, left_deg, right_deg in samples:
                if sample == "after_turn":
                    robot.drive(0.0, math.pi / 6, 1.0)
                state = probe.encoder_state()
                left_rad = state["left_encoder_rad"]
                right_rad = state["right_encoder_rad"]
                expected_right = None if right_deg is None else math.radians(right_deg)
                if (left_rad, right_rad) != (math.radians(left_deg), expected_right):
                    raise RuntimeError(f"unexpected Link encoder sample {sample}: {state}")
                report["exchanges"].append({"query": "encoders", "sample": sample, **state})
            last_tick = state["ticks_ms"]
            for sample, expected, motion in range_samples:
                if motion is not None:
                    robot.drive(*motion)
                state = probe.range_state()
                if state["range_m"] != expected or state["ticks_ms"] <= last_tick:
                    raise RuntimeError(f"unexpected Link range sample {sample}: {state}")
                last_tick = state["ticks_ms"]
                report["exchanges"].append({
                    "query": "range", "sample": sample, "fragmented_reply": sample == "nearer", **state,
                })
            peer.result(timeout=_TIMEOUT_S)
        finally:
            if not peer.done():
                with suppress(OSError):
                    bus.shutdown(socket.SHUT_RDWR)
    enter_maintenance(probe, report)


def _probe_link_soak(console, bus, connections, console_path, report, rounds):
    shield = Mbot2Peer(Robot(room=Room(max_x_m=1.5)))
    report.update(uart=2, correlated_pings=0, socket_reconnections=[])
    probe = Probe(console)

    def serve_initial_telemetry():
        for request in (_BATTERY_REQUEST, *_ENCODER_REQUESTS, _RANGE_REQUEST):
            _reply_on_bus(bus, shield, request)

    with ThreadPoolExecutor(max_workers=1) as pool:
        peer = pool.submit(serve_initial_telemetry)
        try:
            run_traffic(probe, rounds, report)
            peer.result(timeout=_TIMEOUT_S)
        finally:
            if not peer.done():
                with suppress(OSError):
                    bus.shutdown(socket.SHUT_RDWR)

    encoders = report["encoder_state"]
    values = (report["battery_state"]["battery_percent"], encoders["left_encoder_rad"],
              encoders["right_encoder_rad"], report["range_state"]["range_m"])
    if values != (48, 0.0, 0.0, 1.5):
        raise RuntimeError(f"unexpected initial Link telemetry: {values}")
    for attempt in range(20):
        probe = reconnect(probe, connections, str(console_path), report, partial=attempt % 2 == 0)
    enter_maintenance(probe, report)


def _probe_telemetry_stream(console, bus, reopen_console, report, sample_count):
    robot = Robot(room=Room(max_x_m=2.0))
    probe = _start_link_probe(console, report)
    left_request, right_request = _ENCODER_REQUESTS
    timings_ms = []
    fault_counts = {"right_encoder_checksum": 0, "battery_truncated": 0, "range_missing": 0}
    last_tick = -1

    def serve_sample(shield, *, checksum_fault, truncated_battery, missing_range):
        _reply_on_bus(bus, shield, _BATTERY_REQUEST, truncated=truncated_battery)
        _reply_on_bus(bus, shield, left_request)
        _reply_on_bus(bus, shield, right_request, corrupt_checksum=checksum_fault)
        _reply_on_bus(bus, shield, _RANGE_REQUEST, silent=missing_range)

    started = monotonic()
    with ThreadPoolExecutor(max_workers=1) as pool:
        for index in range(sample_count):
            if index == sample_count // 2:
                token, sequence = probe.session, probe.sequence + 2
                probe = _check_readonly_reconnect(probe, bus, reopen_console, robot, report)
                probe.wire.sendall(link.encode(link.READ_STATE, token, sequence))
                _require_quiet("stale session telemetry request", UART0=probe.wire, UART2=bus)
                report["readonly_reconnect"]["stale_request_was_quiet"] = True

            speed = -0.1 if index // 500 % 2 else 0.1
            robot.drive(speed, 0.0, 0.01)
            pose = robot.read()
            battery_percent = index % 101
            checksum_fault = index % 64 == 16
            truncated_battery = index % 64 == 32
            missing_range = index % 64 == 48
            peer = pool.submit(
                serve_sample, Mbot2Peer(robot, battery_percent=battery_percent),
                checksum_fault=checksum_fault, truncated_battery=truncated_battery,
                missing_range=missing_range,
            )
            sample_start = monotonic()
            try:
                battery = probe.battery_state()
                encoders = probe.encoder_state()
                distance = probe.range_state()
                timings_ms.append((monotonic() - sample_start) * 1000)
                peer.result(timeout=_TIMEOUT_S)
            finally:
                if not peer.done():
                    with suppress(OSError):
                        bus.shutdown(socket.SHUT_RDWR)

            left = math.radians(round(math.degrees(pose.left_encoder_rad)))
            right = math.radians(round(math.degrees(pose.right_encoder_rad)))
            expected = (None if truncated_battery else battery_percent, left,
                        None if checksum_fault else right,
                        None if missing_range else round(pose.range_m * 1000) / 1000)
            actual = (battery["battery_percent"], encoders["left_encoder_rad"],
                      encoders["right_encoder_rad"], distance["range_m"])
            if actual != expected:
                raise RuntimeError(f"unexpected telemetry sample {index + 1}: {actual}, expected {expected}")
            ticks = battery["ticks_ms"], encoders["ticks_ms"], distance["ticks_ms"]
            if not last_tick < ticks[0] < ticks[1] < ticks[2]:
                raise RuntimeError(f"non-advancing receipt ticks at sample {index + 1}: {ticks}")
            last_tick = ticks[2]
            fault_counts["right_encoder_checksum"] += checksum_fault
            fault_counts["battery_truncated"] += truncated_battery
            fault_counts["range_missing"] += missing_range

    timings_ms.sort()
    report["telemetry_stream"] = {
        "samples": sample_count,
        "link_read_state_replies": sample_count * 3,
        "uart2_requests": sample_count * 4,
        "unavailable_samples": fault_counts,
        "duration_s": monotonic() - started,
        "sample_round_trip_ms": {
            f"p{p}": timings_ms[math.ceil(sample_count * p / 100) - 1] for p in (50, 95, 99)
        },
    }
    enter_maintenance(probe, report)


def _probe_sdk(console, bus, reopen_console, report):
    robot = Robot(room=Room(max_x_m=1.5))
    shield = Mbot2Peer(robot)
    report["uart"] = 2
    exchanges = report["exchanges"]

    def serve_sample(corrupt_right, missing_range):
        left, right = _ENCODER_REQUESTS
        _reply_on_bus(bus, shield, left)
        _reply_on_bus(bus, shield, right, corrupt_checksum=corrupt_right)
        _reply_on_bus(bus, shield, _RANGE_REQUEST, silent=missing_range)

    def read_sample(pool, adapter, label, expected_range, *, corrupt_right=False, missing_range=False):
        peer = pool.submit(serve_sample, corrupt_right, missing_range)
        try:
            before = monotonic()
            sample = adapter.read_sensors()
            after = monotonic()
            peer.result(timeout=_TIMEOUT_S)
        finally:
            if not peer.done():
                with suppress(OSError):
                    bus.shutdown(socket.SHUT_RDWR)

        pose = robot.read()
        left = math.radians(round(math.degrees(pose.left_encoder_rad)))
        right = None if corrupt_right else math.radians(round(math.degrees(pose.right_encoder_rad)))
        if (sample.left_encoder_rad, sample.right_encoder_rad, sample.range_m) != (left, right, expected_range):
            raise RuntimeError(f"unexpected SDK sensor sample {label}: {sample}")
        if sample.clock_domain != "host_receipt" or not before <= sample.timestamp_s <= after:
            raise RuntimeError(f"unexpected SDK timestamp {label}: {sample}")
        if exchanges and sample.timestamp_s <= exchanges[-1]["timestamp_s"]:
            raise RuntimeError(f"SDK timestamp did not advance for {label}")
        exchanges.append({"sample": label, **asdict(sample)})

    with ThreadPoolExecutor(max_workers=1) as pool:
        with NativeRobot.connect(console, timeout_s=_TIMEOUT_S, wait_for_startup=True) as adapter:
            read_sample(pool, adapter, "at_rest", 1.5)
            robot.drive(0.2, 0.0, 3.0)
            read_sample(pool, adapter, "nearer", 0.9)
            read_sample(pool, adapter, "partial", None, corrupt_right=True, missing_range=True)
        if console.fileno() != -1:
            raise RuntimeError("SDK did not close the first UART0 socket")
        _require_quiet("SDK host detached", UART2=bus)

        reopened = reopen_console()
        with NativeRobot.connect(reopened, timeout_s=_TIMEOUT_S) as adapter:
            read_sample(pool, adapter, "recovered_after_reconnect", 0.9)
        if reopened.fileno() != -1:
            raise RuntimeError("SDK did not close the reopened UART0 socket")
    report["sdk_reconnect"] = {"closed_both_sockets": True, "recovered_on_same_guest": True}


def _stage_link(directory):
    root = Path(__file__).resolve().parents[1]
    volume = f"{directory / 'flash.bin'}@@0x610000"
    for path in ("openmbot/link.py", "firmware/usb_link/main.py", "firmware/usb_link/link_shield.py"):
        source = root / path
        subprocess.run(["mcopy", "-o", "-i", volume, source, f"::{source.name}"],
                       check=True, timeout=_TIMEOUT_S)


def _run(qemu, directory, report, *, link_mode, sdk_mode, telemetry_samples, soak_pings):
    command = [
        qemu, "-nographic", "-machine", "esp32", "-m", "4M", "-monitor", "none", "-nic", "none",
        "-serial", "unix:console.sock,server=on,wait=on",
        "-serial", "null",
        "-serial", "unix:mbuild.sock,server=on,wait=off",
        "-drive", "file=flash.bin,if=mtd,format=raw",
    ]
    with subprocess.Popen(command, cwd=directory, stdin=subprocess.DEVNULL,
                          stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL) as process:
        try:
            with ExitStack() as connections:
                def connect_console():
                    return connections.enter_context(_connect_uart(directory / "console.sock", process))

                console = connect_console()
                if not (link_mode or sdk_mode or telemetry_samples or soak_pings):
                    _read_console(console, b">>> ", "normal boot")
                with _connect_uart(directory / "mbuild.sock", process) as bus:
                    if sdk_mode:
                        _probe_sdk(console, bus, connect_console, report)
                    elif link_mode:
                        _probe_link(console, bus, connect_console, report)
                    elif telemetry_samples:
                        _probe_telemetry_stream(console, bus, connect_console, report, telemetry_samples)
                    elif soak_pings:
                        _probe_link_soak(console, bus, connections, directory / "console.sock",
                                         report, soak_pings)
                    else:
                        _probe(console, bus, report)
        finally:
            if process.poll() is None:
                process.terminate()
                try:
                    process.wait(timeout=2)
                except subprocess.TimeoutExpired:
                    process.kill()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--qemu", required=True, help="Espressif qemu-system-xtensa executable")
    parser.add_argument("--flash", required=True, type=Path, help="prepared 8 MiB emulated flash image")
    modes = parser.add_mutually_exclusive_group()
    modes.add_argument("--link", action="store_true", help="boot Link on UART0 and sample the shield on UART2")
    modes.add_argument("--sdk", action="store_true", help="sample and reconnect through the native Python SDK")
    modes.add_argument("--telemetry-samples", type=int,
                       help=f"verify 64 to {_MAX_TELEMETRY_SAMPLES} Link telemetry samples with fault injection")
    modes.add_argument("--link-soak", nargs="?", type=int, const=_MAX_SOAK_PINGS, metavar="PINGS",
                       help=f"verify initial Link telemetry, {_MAX_SOAK_PINGS:,} pings by default and 20 reconnects")
    args = parser.parse_args()
    if args.telemetry_samples is not None and not 64 <= args.telemetry_samples <= _MAX_TELEMETRY_SAMPLES:
        parser.error(f"--telemetry-samples must be between 64 and {_MAX_TELEMETRY_SAMPLES}")
    if args.link_soak is not None and not 1 <= args.link_soak <= _MAX_SOAK_PINGS:
        parser.error(f"--link-soak PINGS must be between 1 and {_MAX_SOAK_PINGS}")
    report = {"passed": False, "exchanges": []}
    try:
        if not args.flash.is_file():
            raise ValueError("emulated flash must be a regular file")
        qemu = shutil.which(args.qemu)
        if qemu is None:
            raise ValueError("Espressif QEMU executable was not found")
        qemu = str(Path(qemu).resolve())
        version = subprocess.run([qemu, "--version"], capture_output=True, text=True,
                                 timeout=_TIMEOUT_S, check=True)
        report["qemu_version"] = version.stdout.split("\n", 1)[0].strip()
        with args.flash.open("rb") as source:
            image = source.read(_FLASH_SIZE + 1)
        if len(image) != _FLASH_SIZE:
            raise ValueError("expected an 8 MiB emulated flash image")
        report["flash_sha256"] = hashlib.sha256(image).hexdigest()
        with TemporaryDirectory(prefix="mbot-qemu-") as scratch:
            directory = Path(scratch)
            (directory / "flash.bin").write_bytes(image)
            if args.link or args.sdk or args.telemetry_samples or args.link_soak:
                _stage_link(directory)
            _run(qemu, directory, report, link_mode=args.link, sdk_mode=args.sdk,
                 telemetry_samples=args.telemetry_samples, soak_pings=args.link_soak)
        report["passed"] = True
    except (OSError, RuntimeError, ValueError, struct.error, subprocess.SubprocessError) as error:
        report["error"] = str(error)
    print(json.dumps(report, indent=2))
    return 0 if report["passed"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
