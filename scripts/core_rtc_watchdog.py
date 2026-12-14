"""Verify the Core RTC watchdog and Link recovery on a disposable emulator image."""

import argparse
from contextlib import contextmanager
import hashlib
import json
import os
from pathlib import Path
import shutil
import socket
import subprocess
from tempfile import TemporaryDirectory
from time import monotonic, sleep

from openmbot import _motion_wire as motion, link
from scripts.espemu_connected_probe import _connect
from scripts.probe_link_qemu import Probe, enter_maintenance
from scripts.qemu_console import boot_qemu, connect_uart
from scripts.qemu_core_probe import _enter_raw, _raw


_STARTUP = """import native_motion, time
deadline = time.ticks_add(time.ticks_ms(), 500)
while not native_motion.health()[0] and time.ticks_diff(deadline, time.ticks_ms()) > 0:
    time.sleep_ms(10)
rtc_test_in_normal_mode = (native_motion.health()[6], native_motion.rtc_watchdog_witness())
"""


def _require(test, message):
    if not test:
        raise RuntimeError(message)


def _stage(directory, flash):
    startup = directory / "main.py"
    startup.write_text(_STARTUP, encoding="ascii")
    image = directory / "flash.bin"
    shutil.copyfile(flash, image)
    subprocess.run(["mcopy", "-o", "-i", f"{image}@@0x610000", str(startup), "::main.py"],
                   check=True, capture_output=True, timeout=8)


@contextmanager
def _espemu_console(emulator, directory):
    with socket.socket() as reserve:
        reserve.bind(("127.0.0.1", 0))
        address = reserve.getsockname()
    command = [emulator, "--chip", "esp32", "--firmware", "flash.bin", "--psram-size", "4M",
               "--net", "user,restrict=yes", "--uart-tcp", "%s:%d" % address, "--timeout", "25s"]
    environment = dict(os.environ, ESP_EMU_DISABLE_AUTOUPDATES="1", NO_COLOR="1")
    with (directory / "emulator.log").open("wb") as log, subprocess.Popen(
        command, cwd=directory, env=environment, stdin=subprocess.DEVNULL, stdout=log, stderr=log,
    ) as process:
        try:
            with _connect(address, process) as console:
                yield console
        finally:
            if process.poll() is None:
                process.terminate()
                try:
                    process.wait(timeout=2)
                except subprocess.TimeoutExpired:
                    process.kill()
                    process.wait(timeout=2)


@contextmanager
def _qemu_console(qemu, directory):
    with boot_qemu(qemu, directory, uart2=True) as process:
        with connect_uart(directory / "console.sock", process) as console:
            yield console


def _exercise(console, report):
    client = Probe(console)
    client.wait_for(link.STARTUP_DELIMITERS)
    version = client.hello()
    _require(client.capabilities & motion.CAPABILITY, "firmware lacks the emulated control authority")
    _check_normal_mode(client)
    _require(client.request(motion.ARM) == motion.ACK, "could not establish an armed, motionless lease")
    enter_maintenance(client, report)
    _enter_raw(console)
    normal, before, state = _raw(console, """import json, machine, native_motion, time
print(json.dumps([rtc_test_in_normal_mode, native_motion.rtc_watchdog_status(), native_motion.health()]))
""", "RTC watchdog before trigger")
    _require(normal == [False, False] and before["boot_disarmed"] and not before["rtc_system_reset"]
             and not before["rtc_watchdog_enabled"] and state[0] and state[5:7] == [0, True],
             f"unexpected RTC watchdog or motion state at startup: {normal}, {before}, {state}")
    report["initial_guard"] = before

    armed, enabled, ticks = _raw(console, """machine.RTC().memory(b'openmbot-rtc-watchdog')
before = native_motion.health()[2]
armed = native_motion.rtc_watchdog_witness()
enabled = native_motion.rtc_watchdog_status()['rtc_watchdog_enabled']
time.sleep_ms(60)
print(json.dumps([armed, enabled, native_motion.health()[2] - before]))
""", "arm RTC watchdog in maintenance")
    report["arm"] = {"accepted": armed, "enabled": enabled, "control_ticks": ticks}
    _require(armed and enabled and ticks >= 3, f"RTC watchdog was not armed with control still running: {report['arm']}")

    started = monotonic()
    retired = link.encode(link.PING, client.session, client.sequence + 1, b"before RTC watchdog")
    client.wait_for(link.STARTUP_DELIMITERS)
    _require(client.hello() == version, "Link version changed after RTC watchdog")
    report["recovery_after_arm_report_ms"] = (monotonic() - started) * 1000
    console.sendall(retired)
    _check_normal_mode(client)

    for tag in range(128):
        client.ping(tag.to_bytes(4, "little"))
    enter_maintenance(client, {})
    _enter_raw(console)
    normal, after, state, retained = _raw(console, """import json, machine, native_motion
print(json.dumps([rtc_test_in_normal_mode, native_motion.rtc_watchdog_status(), native_motion.health(),
                  machine.RTC().memory() == b'openmbot-rtc-watchdog']))
""", "RTC watchdog reset diagnostics")
    report["reset"] = after
    report["rtc_memory_retained"] = retained
    _require(normal == [False, False] and after["boot_disarmed"] and after["rtc_system_reset"]
             and after["idf_watchdog_reset"] and not after["rtc_watchdog_enabled"] and state[0]
             and state[5:7] == [0, True] and retained,
             f"unexpected RTC watchdog recovery: {normal}, {after}, {state}, retained={retained}")
    report.update(retired_session_rejected=True, correlated_pings=128)


def _check_normal_mode(client):
    # Link starts before MicroPython runs main.py. Leave the guest in normal
    # mode while the startup script checks the watchdog guard.
    for tag in range(20):
        client.ping(bytes((tag,)))
        sleep(0.05)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    backend = parser.add_mutually_exclusive_group(required=True)
    backend.add_argument("--qemu", help="Espressif QEMU executable")
    backend.add_argument("--emulator", help="Espressif ESP Emulator executable")
    parser.add_argument("--flash", required=True, type=Path, help="8 MiB emulated Core image with the RTC witness")
    args = parser.parse_args()
    report = {"passed": False}
    try:
        executable = shutil.which(args.qemu or args.emulator)
        if executable is None or args.flash.stat().st_size != 8 * 1024 * 1024:
            raise ValueError("the witness requires an emulator and an 8 MiB Core flash image")
        report["flash_sha256"] = hashlib.sha256(args.flash.read_bytes()).hexdigest()
        report["emulator_version"] = subprocess.check_output(
            [executable, "--version"], stderr=subprocess.DEVNULL, timeout=5, text=True,
        ).splitlines()[0]
        open_console = _qemu_console if args.qemu else _espemu_console
        with TemporaryDirectory(prefix="mbot-rwdt-") as work:
            directory = Path(work)
            _stage(directory, args.flash)
            with open_console(str(Path(executable).resolve()), directory) as console:
                _exercise(console, report)
        report["passed"] = True
    except (OSError, RuntimeError, ValueError, subprocess.SubprocessError) as error:
        report["error"] = str(error)
    print(json.dumps(report, indent=2))
    return 0 if report["passed"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
