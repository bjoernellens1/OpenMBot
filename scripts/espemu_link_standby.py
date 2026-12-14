"""Check standby recovery on a disposable native Link image in ESP Emulator."""

import argparse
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
from scripts.qemu_console import send_program
from scripts.qemu_core_probe import _enter_raw, _raw


_STANDBY = 0x70
_PREAMBLE = bytes([0x55]) * 16 + b"\0\0"


def _require(test, message):
    if not test:
        raise RuntimeError(message)


def _wake_session(client, version):
    old_session, sequence = client.session, client.sequence
    client.wait_for(link.STARTUP_DELIMITERS)
    client.wire.sendall(link.encode(link.PING, old_session, sequence + 1, b"retired"))
    # A reply to the retired PING before HELLO is a protocol failure.
    _require(client.hello() == version, "device version changed during standby")
    client.ping(b"fresh wake session")


def _trial(console, uart, report):
    client = Probe(console)
    client.wait_for(link.STARTUP_DELIMITERS)
    version = client.hello()
    _require(client.capabilities & motion.CAPABILITY, "standby image lacks the emulated control authority")
    _require(client.request(motion.ARM) == motion.ACK, "could not establish an armed, motionless lease")
    before = client.status()["ticks_ms"]
    _require(not client.request(_STANDBY, bytes((int(uart),))), "unexpected standby acknowledgement")
    wake_started = monotonic()
    if uart:
        # Let the guest drain the acknowledgement and enter light sleep.
        sleep(0.040)
        console.sendall(_PREAMBLE)
    _wake_session(client, version)
    wake_rtt_ms = (monotonic() - wake_started) * 1000
    after = client.status()["ticks_ms"]

    for tag in range(128):
        client.ping(tag.to_bytes(4, "little"))
    enter_maintenance(client, report)
    _enter_raw(console)
    result, stack, motion_state = _raw(console, """import json, native_core, native_motion
status = native_core.health()
print(json.dumps([[status[key] for key in ('standby_result', 'standby_wake', 'standby_call_us', 'standby_disarmed')],
                  status.get('min_link_stack_bytes'), native_motion.health()]))
""", "standby wake diagnostics")
    error, cause, elapsed, disarmed = result
    _require(error == 0 and disarmed and motion_state[0] and motion_state[5] == 0,
             f"light-sleep recovery failed: {result}, control={motion_state}")
    _require(cause == "timer" or (uart and cause == "uart"), f"unexpected wake source: {cause}")
    _require(0 < elapsed < 400000 and after - before >= elapsed // 1000 - 1
             and (cause != "timer" or elapsed >= 250000),
             f"clock did not account for light sleep: {before}, {after}, {elapsed}")
    _require(stack is None or stack > 0, "Link task had no stack headroom")
    report.update(wake_cause=cause, sleep_call_us=elapsed, ticks_progressed_ms=after-before, host_recovery_ms=wake_rtt_ms,
                  disarmed_before_hello=disarmed, retired_session_rejected=True, correlated_pings=128)
    if stack is not None:
        report["min_link_stack_bytes"] = stack

    if not uart:
        send_program(console, """import machine
machine.RTC().memory(b'openmbot-wake')
machine.deepsleep(80)
""")
        _wake_session(client, version)
        enter_maintenance(client, {})
        _enter_raw(console)
        deep = _raw(console, """import json, machine, native_motion
print(json.dumps([machine.reset_cause() == machine.DEEPSLEEP_RESET,
                  machine.wake_reason() == machine.TIMER_WAKE,
                  machine.RTC().memory() == b'openmbot-wake', native_motion.health()[5] == 0]))
""", "deep-sleep wake diagnostics")
        _require(deep == [True] * 4, f"deep-sleep timer, RTC memory or motion check failed: {deep}")
        report["deep_timer"] = {"booted": True, "rtc_memory_retained": True, "retired_session_rejected": True,
                                "disarmed_in_maintenance": True}


def _run(emulator, directory, source, uart, report):
    flash = directory / "flash.bin"
    shutil.copyfile(source, flash)
    with socket.socket() as reserve:
        reserve.bind(("127.0.0.1", 0))
        address = reserve.getsockname()
    command = [emulator, "--chip", "esp32", "--firmware", str(flash), "--psram-size", "4M",
               "--net", "user,restrict=yes", "--uart-tcp", "%s:%d" % address, "--timeout", "25s"]
    environment = dict(os.environ, ESP_EMU_DISABLE_AUTOUPDATES="1", NO_COLOR="1")
    with (directory / "emulator.log").open("wb") as log, subprocess.Popen(
        command, cwd=directory, env=environment, stdin=subprocess.DEVNULL, stdout=log, stderr=log,
    ) as process:
        try:
            with _connect(address, process) as console:
                console.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
                _trial(console, uart, report)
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
    parser.add_argument("--flash", required=True, type=Path, help="8 MiB emulated Core image with the standby witness")
    parser.add_argument("--require-uart", action="store_true", help="require UART0 as the reported wake source")
    args = parser.parse_args()
    report = {"passed": False}
    try:
        emulator = shutil.which(args.emulator)
        if emulator is None or args.flash.stat().st_size != 8 * 1024 * 1024:
            raise ValueError("the witness requires ESP Emulator and an 8 MiB Core flash image")
        report["flash_sha256"] = hashlib.sha256(args.flash.read_bytes()).hexdigest()
        with TemporaryDirectory(prefix="mbot-standby-") as name:
            for case, uart in (("timer", False), ("uart_preamble", True)):
                directory = Path(name) / case
                directory.mkdir()
                report[case] = {}
                _run(str(Path(emulator).resolve()), directory, args.flash, uart, report[case])
        _require(not args.require_uart or report["uart_preamble"]["wake_cause"] == "uart",
                 "preamble test returned through the RTC timer fallback")
        report["passed"] = True
    except (OSError, RuntimeError, ValueError, subprocess.SubprocessError) as error:
        report["error"] = str(error)
    print(json.dumps(report, indent=2))
    return 0 if report["passed"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
