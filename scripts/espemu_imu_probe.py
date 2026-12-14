"""Verify the opt-in Core IMU cache against a synthetic CyberPi I2C device."""

import argparse
from concurrent.futures import ThreadPoolExecutor
from concurrent.futures import TimeoutError as FutureTimeout
from contextlib import suppress
import hashlib
import json
from math import isclose, pi
import os
from pathlib import Path
import shutil
import socket
import struct
import subprocess
import sys
from tempfile import TemporaryDirectory
from time import monotonic, sleep

from openmbot import link
from scripts.espemu_connected_probe import _connect
from scripts.probe_link_qemu import Probe, enter_maintenance, run_traffic
from scripts.qemu_core_probe import _enter_raw, _raw


_SETUP = {0x6B: 0, 0x1A: 1, 0x19: 9, 0x1B: 8, 0x1C: 8}
_PATTERN = (-2048, 0, 8192, 0x7654, 6550, -3275, 0)


def _fixture(api):
    class Imu(api.Device):
        def __init__(self):
            super().__init__(None)
            self.mode = "wrong_id"
            self.identity_reads = 0
            self.configured = {}
            self.configuration_writes = 0
            self.ready_reads = 0
            self.empty_reads = 0
            self.pointer = None
            self.sample = b""

        def claims(self):
            return [api.i2c_claim(0x69, 18, 19)]

        def i2c(self, transaction):
            if transaction.bus != 1:
                raise RuntimeError("IMU accessed through the wrong I2C controller")
            mode = self.mode
            if mode == "missing":
                self.configured.clear()
                return False, b""
            if transaction.write:
                self.pointer, *values = transaction.write
                self.sample = b""
                if values:
                    if mode == "wrong_id" or values != [_SETUP.get(self.pointer)]:
                        raise RuntimeError(f"unexpected IMU configuration: {transaction.write.hex()}")
                    self.configured[self.pointer] = values[0]
                    self.configuration_writes += 1
            if not transaction.read_len:
                return True, b""
            if self.pointer == 0x75 and transaction.read_len == 1:
                self.identity_reads += 1
                return True, bytes((0x01 if mode == "wrong_id" else 0x2E,))
            if self.pointer == 0x3A and self.configured == _SETUP:
                ready = mode != "not_ready"
                if ready:
                    self.ready_reads += 1
                else:
                    self.empty_reads += 1
                values = (0,) * 7 if mode == "zero" else _PATTERN
                self.sample = struct.pack(">B7h", ready, *values)
            count = transaction.read_len
            if count > len(self.sample):
                raise RuntimeError(f"unexpected IMU read: register={self.pointer}, size={count}")
            response, self.sample = self.sample[:count], self.sample[count:]
            self.pointer += count
            return True, response

    return Imu()


def _read(console):
    return _raw(console, "print(json.dumps(native_imu.read()))", "cached IMU")


def _await_sample(read, predicate, label):
    end = monotonic() + 4
    while monotonic() < end:
        sample = read()
        if predicate(sample):
            return sample
        sleep(0.03)
    raise RuntimeError(f"IMU did not reach {label}: {sample}")


def _require(test, message):
    if not test:
        raise RuntimeError(message)


def _check_null(sample, status):
    _require(sample["status"] == status and sample["acceleration_mps2"] is None
             and sample["gyro_rad_s"] is None, f"invalid {status} state: {sample}")


def _exercise(console, fixture, report):
    probe = Probe(console)
    report["correlated_pings"] = 0
    run_traffic(probe, 128, report)
    _require(fixture.identity_reads > 0 and not fixture.configuration_writes, "unidentified IMU was configured")
    initial = probe.imu_state()
    _check_null(initial, "unavailable")
    _require(initial["sequence"] == initial["receipt_us"] == 0, "unidentified IMU advanced the cache")

    fixture.mode = "normal"
    fresh = _await_sample(probe.imu_state, lambda s: s["status"] == "fresh", "identified and fresh")
    _require((fresh["frame"], fresh["source"], fresh["calibration"]) == ("sensor", "mpu6887", "emulated_nominal"),
             "IMU metadata did not identify the fixture")
    expected = (-9.80665 / 4, 0, 9.80665, 100 * pi / 180, -50 * pi / 180, 0)
    _require(all(isclose(actual, value, abs_tol=1e-5) for actual, value in
                 zip(fresh["acceleration_mps2"] + fresh["gyro_rad_s"], expected, strict=True)),
             f"unexpected signed IMU vector: {fresh}")

    fixture.mode = "not_ready"
    stale = _await_sample(probe.imu_state, lambda s: s["status"] == "stale", "data-ready loss")
    _check_null(stale, "stale")
    _require(stale["sequence"] >= fresh["sequence"] and stale["receipt_us"] >= fresh["receipt_us"],
             "stale state lost its previous receipt")
    _require(probe.imu_state() == stale and fixture.empty_reads > 0, "an unreadied sample advanced the cache")

    fixture.mode = "zero"
    zero = _await_sample(probe.imu_state, lambda s: s["status"] == "fresh" and s["sequence"] > stale["sequence"],
                         "valid zero")
    _require(zero["acceleration_mps2"] == zero["gyro_rad_s"] == (0, 0, 0), "the ready zero vector was lost")

    fixture.mode = "missing"
    lost = _await_sample(probe.imu_state, lambda s: s["status"] == "stale", "I2C NACK")
    _check_null(lost, "stale")
    _require(lost["sequence"] >= zero["sequence"] and lost["receipt_us"] >= zero["receipt_us"]
             and (lost["sequence"] == zero["sequence"]) == (lost["receipt_us"] == zero["receipt_us"]),
             "I2C NACK lost its previous receipt")
    _require(probe.imu_state() == lost, "a missing sensor advanced the cache")
    probe.ping(b"Link during IMU loss")
    _require(probe.battery_state()["battery_percent"] is None, "inactive UART2 reported a battery value")

    fixture.mode = "normal"
    recovered = _await_sample(probe.imu_state, lambda s: s["status"] == "fresh" and s["sequence"] > lost["sequence"],
                              "recovery")
    _require(recovered["receipt_us"] > lost["receipt_us"] and fixture.configuration_writes >= 2 * len(_SETUP),
             "IMU did not reconfigure after disappearance")

    fixture.mode = "not_ready"
    carried = _await_sample(probe.imu_state, lambda s: s["status"] == "stale", "maintenance comparison")
    enter_maintenance(probe, report)
    _enter_raw(console)
    locked = _raw(console, """import json, machine, native_imu, native_core, gc, time
try:
    machine.I2C(1)
except ValueError as error:
    print(json.dumps('OpenMBot Core' in str(error)))
else:
    print('false')
""", "native I2C ownership")
    _require(locked, "VM opened the native I2C controller")
    _require(_read(console) == carried, "Link and MicroPython did not report the same expired cache")
    fixture.mode = "normal"
    _await_sample(lambda: _read(console), lambda s: s["status"] == "fresh", "MicroPython recovery")

    before, during, elapsed, receipt_offset = _raw(console, """before = native_imu.read()
start = time.ticks_us()
value = 1
while time.ticks_diff(time.ticks_us(), start) < 500000:
    for i in range(250):
        value = (value * 17 + i) & 65535
    work = [bytearray(512) for _ in range(12)]
    gc.collect()
during = native_imu.read()
print(json.dumps([before, during, time.ticks_diff(time.ticks_us(), start),
                  time.ticks_diff(time.ticks_add(0, during['receipt_us']), start)]))
""", "IMU acquisition with compute and GC")
    samples = during["sequence"] - before["sequence"]
    _require(35 <= samples <= 56 and 0 < receipt_offset <= elapsed and during["status"] == "fresh",
             f"IMU did not sustain acquisition while the VM was busy: {samples} samples in {elapsed} us")
    report["compute_gc"] = {"samples": samples, "elapsed_us": elapsed, "rate_hz": samples * 1e6 / elapsed}

    before, start, end, during = _raw(console, """import native_timer_latch
before = native_imu.read()['sequence']
start, end, _, _, _, _ = native_timer_latch.hold(350)
print(json.dumps([before, start, end, native_imu.read()]))
""", "IMU acquisition through scheduler hold")
    samples = during["sequence"] - before
    _require(samples > 20 and start <= during["receipt_us"] <= end + 10000 and during["status"] == "fresh",
             f"IMU stopped advancing during the scheduler hold: {samples}")
    report["scheduler_hold"] = {"samples": samples, "elapsed_us": end - start}

    profile = _raw(console, "print(json.dumps(native_core.health()))", "IMU runtime and stack")
    if "uptime_us" in profile:
        _require(profile["imu_cpu_us"] > 0 and profile["min_imu_stack_bytes"] > 0, "IMU profiling failed")
        report["profile"] = {key: profile[key] for key in ("imu_cpu_us", "min_imu_stack_bytes")}
    report.update(native_i2c_reserved=locked, binding_matches_link=True, unrecognized_id=initial, signed_si=fresh,
                  data_ready_lost=stale, valid_zero=zero, missing=lost, recovered=recovered)


def _run(emulator, api, directory, source, report):
    flash = directory / "flash.bin"
    shutil.copyfile(source, flash)
    with socket.socket() as uart, socket.socket() as cosim:
        uart.bind(("127.0.0.1", 0))
        cosim.bind(("127.0.0.1", 0))
        address, cosim_address = uart.getsockname(), cosim.getsockname()
    command = [emulator, "--chip", "esp32", "--firmware", str(flash), "--psram-size", "4M",
               "--net", "user,restrict=yes", "--uart-tcp", "%s:%d" % address,
               "--cosim-tcp", "%s:%d" % cosim_address, "--timeout", "30s"]
    environment = dict(os.environ, ESP_EMU_DISABLE_AUTOUPDATES="1", NO_COLOR="1")
    fixture = _fixture(api)
    with (directory / "emulator.log").open("wb") as log, subprocess.Popen(
        command, cwd=directory, env=environment, stdin=subprocess.DEVNULL, stdout=log, stderr=log,
    ) as process:
        try:
            with _connect(address, process) as console:
                session = api.Session(cosim_address[1], [fixture], name="OpenMBot IMU fixture")
                with ThreadPoolExecutor(1) as pool, session.sock:
                    reader = pool.submit(session.run)
                    try:
                        _exercise(console, fixture, report)
                    finally:
                        fixture.finish()
                        try:
                            errors = reader.result(timeout=2)
                        except FutureTimeout as error:
                            with suppress(OSError):
                                session.sock.shutdown(socket.SHUT_RDWR)
                            raise RuntimeError("virtual IMU did not close its session") from error
                        _require(not errors, f"virtual IMU failed: {errors}")
        finally:
            if process.poll() is None:
                process.terminate()
                try:
                    process.wait(timeout=2)
                except subprocess.TimeoutExpired:
                    process.kill()
                    process.wait(timeout=2)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--emulator", required=True, help="Espressif ESP Emulator executable")
    parser.add_argument("--cosim-tools", type=Path, required=True, help="tools directory from ESP Emulator v1.5.0")
    parser.add_argument("--flash", type=Path, required=True, help="disposable 8 MiB emulated Core flash with IMU enabled")
    args = parser.parse_args()
    report = {"passed": False}
    try:
        emulator = shutil.which(args.emulator)
        if emulator is None or args.flash.stat().st_size != 8 * 1024 * 1024:
            raise ValueError("the witness requires ESP Emulator and an 8 MiB Core flash image")
        if not (args.cosim_tools / "cosim_tcp/__init__.py").is_file():
            raise ValueError("ESP Emulator co-simulation tools are required")
        sys.path.insert(0, str(args.cosim_tools.resolve()))
        import cosim_tcp as api

        report["flash_sha256"] = hashlib.sha256(args.flash.read_bytes()).hexdigest()
        with TemporaryDirectory(prefix="mbot-imu-") as work:
            _run(str(Path(emulator).resolve()), api, Path(work), args.flash, report)
        report["passed"] = True
    except (ImportError, OSError, RuntimeError, ValueError, subprocess.SubprocessError) as error:
        report["error"] = str(error)
    print(json.dumps(report, indent=2))
    return 0 if report["passed"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
