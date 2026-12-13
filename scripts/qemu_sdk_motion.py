"""Verify native SDK sensing and watchdog-controlled virtual wheels in QEMU."""

import argparse
from concurrent.futures import ThreadPoolExecutor
from contextlib import ExitStack, suppress
from dataclasses import asdict
import hashlib
import json
import math
from pathlib import Path
import shutil
import socket
import struct
import subprocess
from tempfile import TemporaryDirectory
from time import monotonic, sleep

from openmbot import NativeRobot, link
from openmbot import _motion_wire as motion
from openmbot.sim import Robot, Room
from openmbot.virtual_mbuild import Mbot2Peer
from scripts.motion_example import exercise_turn, software_examples
from scripts.qemu_console import local_socket_address
from scripts.qemu_latch_monitor import LatchMonitor, word_symbol_address
from scripts.qemu_mbuild_smoke import (
    _ENCODER_REQUESTS, _FLASH_SIZE, _RANGE_REQUEST, _TIMEOUT_S,
    _connect_uart, _reply_on_bus, _stage_link,
)
from scripts.virtual_wheel_projection import WheelProjection


_HOLD_MS = 450
_LEASE_S = 0.3
_TURN = (0, 1500)
_REVERSE = (-100, 0)
_REFUSED = "Native emulated command refused"


def _stage_motion(directory):
    _stage_link(directory)
    root = Path(__file__).resolve().parents[1]
    volume = f"{directory / 'flash.bin'}@@0x610000"
    for source, target in (
        (root / "firmware/usb_link/main.py", "link_runtime.py"),
        (Path(motion.__file__), "motion_wire.py"),
        (root / "firmware/feasibility/sdk_motion/main.py", "main.py"),
    ):
        subprocess.run(["mcopy", "-o", "-i", volume, source, f"::{target}"],
                       check=True, timeout=_TIMEOUT_S)


def _require(condition, diagnostic):
    if not condition:
        raise RuntimeError(diagnostic)


def _packed(velocity):
    return int.from_bytes(struct.pack("<hh", *velocity), "little")


def _rates(snapshot):
    return snapshot.left_wheel_rad_s, snapshot.right_wheel_rad_s


def _pose(snapshot):
    return (snapshot.x_m, snapshot.y_m, snapshot.yaw_rad,
            snapshot.left_encoder_rad, snapshot.right_encoder_rad)


def _sensor_sample(pool, native, bus, shield, model):
    def respond():
        for request in (*_ENCODER_REQUESTS, _RANGE_REQUEST):
            _reply_on_bus(bus, shield, request)

    peer = pool.submit(respond)
    try:
        before = monotonic()
        sample = native.read_sensors()
        after = monotonic()
        peer.result(timeout=_TIMEOUT_S)
    finally:
        if not peer.done():
            with suppress(OSError):
                bus.shutdown(socket.SHUT_RDWR)
    expected = model.read()
    expected_left = math.radians(round(math.degrees(expected.left_encoder_rad)))
    expected_right = math.radians(round(math.degrees(expected.right_encoder_rad)))
    _require(sample.clock_domain == "host_receipt" and before <= sample.timestamp_s <= after,
             f"unexpected sensor receipt time: {sample}")
    _require((sample.left_encoder_rad, sample.right_encoder_rad) == (expected_left, expected_right),
             f"UART2 encoder sample did not match the projected wheels: {sample}")
    received_range = sample.range_m
    expected_range = expected.range_m
    if received_range is None or expected_range is None:
        _require(received_range is expected_range, f"unexpected range validity: {sample}")
    else:
        _require(math.isclose(received_range, expected_range, abs_tol=0.001),
                 f"UART2 range did not match the projected robot: {sample}")
    return sample


def _expect_drive_refused(native, state, *, linear=0.1, angular=0.0):
    try:
        native.command_velocity(linear, angular, _LEASE_S)
    except RuntimeError as error:
        if str(error) != _REFUSED:
            raise
    else:
        raise RuntimeError(f"QEMU accepted motion while {state}")


def _assert_active(velocity, observe, expected_rates):
    word, snapshot = observe()
    _require(word == _packed(velocity), "observed guest setpoint differs from the accepted command")
    _require(all(math.isclose(a, b) for a, b in zip(_rates(snapshot), expected_rates)),
             f"unexpected projected wheel rates: {_rates(snapshot)}")
    return word, snapshot


def _start(native, velocity, observe, expected_rates):
    linear, angular = velocity
    native.command_velocity(linear / 1000, angular / 1000, _LEASE_S)
    return _assert_active(velocity, observe, expected_rates)


def _await_stop(observe, active):
    deadline = monotonic() + 1.0
    while monotonic() < deadline:
        word, snapshot = observe()
        if word == 0:
            _require(_rates(snapshot) == (0.0, 0.0), "zero setpoint left a virtual wheel moving")
            return snapshot
        _require(word == active, "guest changed the setpoint before expiry")
        sleep(0.005)
    raise RuntimeError("guest setpoint did not expire")


def _assert_stopped(observe, stopped):
    word, later = observe()
    _require(word == 0 and _rates(later) == (0.0, 0.0) and _pose(later) == _pose(stopped),
             "the stopped virtual wheels did not remain stationary")


def _reject_replay(client, session, sequence, velocity, observe, stopped):
    payload = struct.pack(motion.DRIVE_FORMAT, *velocity, 300)
    client.wire.sendall(link.encode(motion.DRIVE, session, sequence, payload))
    # A reply to replay would be mismatched and fail this correlated exchange.
    client.ping(b"check-stationary")
    _assert_stopped(observe, stopped)


def _report_stop(started, stopped):
    return {
        "running_wheel_rad_s": _rates(started),
        "stopped_wheel_rad_s": _rates(stopped),
        "encoder_deltas_rad": (
            stopped.left_encoder_rad - started.left_encoder_rad,
            stopped.right_encoder_rad - started.right_encoder_rad,
        ),
    }


def _exercise(console, connections, first, bus, monitor, address, report):
    model = Robot(room=Room(max_x_m=1.5))
    shield = Mbot2Peer(model)
    projection = WheelProjection(model)

    def observe():
        word = monitor.read_word(address)
        return word, projection.observe_setpoint(word, monotonic())

    with ThreadPoolExecutor(max_workers=1) as pool:
        word, idle = observe()
        _require(word == 0, "guest booted with active output")
        _expect_drive_refused(first, "disarmed")
        _assert_stopped(observe, idle)

        first.arm()
        for malformed in (b"", struct.pack(motion.DRIVE_FORMAT, motion.MAX_LINEAR_MM_S + 1, 0, 300)):
            reply = first._client.request(motion.DRIVE, malformed)
            _require(reply == motion.REFUSED, "guest accepted a malformed or out-of-bounds DRIVE")
            _assert_stopped(observe, idle)
        report["malformed_and_out_of_bounds_refused"] = True
        start = stopped = request_start = None

        def read_turn_sample():
            nonlocal stopped, request_start
            if start is not None:
                _, stopped = observe()
                _require(monotonic() - request_start < _LEASE_S,
                         "manual-stop observation missed the lease window")
                _assert_stopped(observe, stopped)
            sample = _sensor_sample(pool, first, bus, shield, model)
            if start is None:
                request_start = monotonic()
            return sample

        def advance_turn(seconds):
            nonlocal start
            active, start = _assert_active(_TURN, observe, (-3.0, 3.0))
            sleep(seconds)
            _require(observe()[0] == active, "turn expired before requesting explicit stop")

        before, after = exercise_turn(first, advance_turn, read_sample=read_turn_sample)
        report["at_rest"] = asdict(before)
        report["manual_stop"] = _report_stop(start, stopped)
        left_delta, right_delta = report["manual_stop"]["encoder_deltas_rad"]
        _require(left_delta < 0 < right_delta, "manual-stop turn did not rotate both wheel encoders")
        report["after_turn"] = asdict(after)
        _expect_drive_refused(first, "disarmed")

        first.arm()
        client = first._client
        # Cross the ESP32 small-integer boundary without replaying a billion requests.
        client.sequence = 0x3FFFFFFF
        active, start = _start(first, _TURN, observe, (-3.0, 3.0))
        generation = client.sequence
        _expect_drive_refused(first, "a lease is active", linear=0.0, angular=-1.5)
        _require(observe()[0] == active, "refused renewal changed the guest output")
        report["active_lease_replacement_refused"] = True
        held = pool.submit(client.request, link.PING, b"H" + struct.pack("<H", _HOLD_MS))
        stopped = _await_stop(observe, active)
        _require(not held.done(), "setpoint was first observed inactive after the hold returned")
        begin, end, before, earlier, after, later = struct.unpack("<QQIIII", held.result(timeout=2))
        _require(end - begin >= 1000 * _HOLD_MS and (before, after, later - earlier) == (generation, 0, 1),
                 "C hold did not bracket expiry while the scheduler was locked")
        report["held_scheduler"] = _report_stop(start, stopped)
        report["held_scheduler"]["lease_sequence"] = generation
        report["held_scheduler"]["held_us"] = end - begin
        report["held_scheduler"]["observed_zero_before_reply"] = True
        retired_session = client.session
        _reject_replay(client, retired_session, generation, _REVERSE, observe, stopped)

        active, start = _start(first, _REVERSE, observe, (-10 / 3, -10 / 3))
        retired_sequence = client.sequence + 1
        first.close()
        stopped = _await_stop(observe, active)
        report["detached"] = _report_stop(start, stopped)
        second = connections.enter_context(NativeRobot.connect_emulated(console, timeout_s=_TIMEOUT_S))
        _expect_drive_refused(second, "disarmed after reconnect")
        second.arm()
        _reject_replay(second._client, retired_session, retired_sequence, _REVERSE, observe, stopped)
        report["after_reconnect"] = asdict(_sensor_sample(pool, second, bus, shield, model))
        report["reconnect_disarmed_and_replay_rejected"] = True
        _assert_stopped(observe, stopped)

        # Use the final uint32 sequence and reconnect while the setpoint is still active.
        second._client.sequence = 0xFFFFFFFE
        started = monotonic()
        second.command_velocity(0.0, 1.5, 0.5)
        _assert_active(_TURN, observe, (-3.0, 3.0))
        _require(second._client.sequence == 0xFFFFFFFF, "final Link sequence was not exercised")
        second.close()
        _assert_active(_TURN, observe, (-3.0, 3.0))
        third = connections.enter_context(NativeRobot.connect_emulated(console, timeout_s=_TIMEOUT_S))
        word, stopped = observe()
        elapsed = monotonic() - started
        _require(word == 0 and elapsed < 0.5, "fresh HELLO did not clear the live setpoint")
        _expect_drive_refused(third, "disarmed by HELLO during the previous lease")
        _assert_stopped(observe, stopped)
        report["warm_reconnect"] = {"previous_lease_sequence": 0xFFFFFFFF, "zero_observed_s": elapsed}


def _run(qemu, directory, address, report):
    command = [
        qemu, "-nographic", "-machine", "esp32", "-m", "4M", "-nic", "none",
        "-monitor", "unix:monitor.sock,server=on,wait=off",
        "-serial", "unix:console.sock,server=on,wait=on", "-serial", "null",
        "-serial", "unix:mbuild.sock,server=on,wait=off",
        "-drive", "file=flash.bin,if=mtd,format=raw",
    ]
    with subprocess.Popen(command, cwd=directory, stdin=subprocess.DEVNULL,
                          stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL) as process:
        try:
            console = directory / "console.sock"
            deadline = monotonic() + _TIMEOUT_S
            while not console.is_socket():
                _require(process.poll() is None and monotonic() < deadline, "QEMU did not open UART0")
                sleep(0.01)
            with local_socket_address(console) as console_address, ExitStack() as connections:
                first = connections.enter_context(NativeRobot.connect_emulated(
                    console_address, timeout_s=_TIMEOUT_S, wait_for_startup=True,
                ))
                bus = connections.enter_context(_connect_uart(directory / "mbuild.sock", process))
                monitor = connections.enter_context(LatchMonitor(directory / "monitor.sock"))
                _exercise(console_address, connections, first, bus, monitor, address, report)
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
    parser.add_argument("--elf", required=True, type=Path, help="matching guest ELF with the setpoint symbol")
    args = parser.parse_args()
    report = {"passed": False}
    try:
        if not args.flash.is_file() or not args.elf.is_file():
            raise ValueError("emulated flash and matching guest ELF must be regular files")
        qemu = shutil.which(args.qemu)
        if qemu is None:
            raise ValueError("Espressif QEMU executable was not found")
        qemu = str(Path(qemu).resolve())
        version = subprocess.run([qemu, "--version"], capture_output=True, text=True,
                                 timeout=_TIMEOUT_S, check=True)
        report["qemu_version"] = version.stdout.splitlines()[0]
        with args.flash.open("rb") as source:
            image = source.read(_FLASH_SIZE + 1)
        if len(image) != _FLASH_SIZE:
            raise ValueError("expected an 8 MiB emulated flash image")
        digest = hashlib.sha256(image).hexdigest()
        report["flash_sha256"] = digest
        address = word_symbol_address(args.elf, "active_setpoint")
        report["software_examples"] = software_examples()
        with TemporaryDirectory(prefix="mbot-sdk-motion-") as scratch:
            directory = Path(scratch)
            (directory / "flash.bin").write_bytes(image)
            _stage_motion(directory)
            _run(qemu, directory, address, report)
        with args.flash.open("rb") as source:
            _require(hashlib.sha256(source.read(_FLASH_SIZE + 1)).hexdigest() == digest,
                     "source flash image changed during verification")
        report["source_flash_unchanged"] = True
        report["passed"] = True
    except (OSError, RuntimeError, ValueError, struct.error, subprocess.SubprocessError) as error:
        report["error"] = str(error)
    print(json.dumps(report, indent=2))
    return 0 if report["passed"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
