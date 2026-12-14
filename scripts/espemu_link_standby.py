"""Check standby recovery on a disposable native Link image in ESP Emulator."""

import argparse
from concurrent.futures import ThreadPoolExecutor
from datetime import datetime, timezone
import hashlib
import json
import os
from pathlib import Path
import shutil
import socket
import subprocess
from tempfile import TemporaryDirectory
from threading import Event
from time import monotonic, sleep

from openmbot import _motion_wire as motion, link
from scripts.espemu_connected_probe import (
    _GATEWAY, _HOSTNAME, _PASSWORD, _SSID, _certificates, _connect, _receive,
)
from scripts.probe_link_qemu import Probe, enter_maintenance
from scripts.qemu_console import send_program
from scripts.qemu_core_probe import _enter_raw, _raw


_STANDBY = 0x70
_PREAMBLE = bytes([0x55]) * 16 + b"\0\0"
_RETIRED_REPLY_TIMEOUT_S = 0.08
_CONNECTED_PHASES = ((20, 1), (20, 2))
_CONNECTED_STARTUP = """
import machine, native_core, network, time
from connected import Peer, Telemetry
from connected_board import TlsMirror

machine.RTC().datetime(clock)
station = network.WLAN(network.WLAN.IF_STA)


def transmit(rate, epoch):
    station.active(True)
    try:
        station.connect(ssid, password)
        until = native_core.monotonic_us() + 8_000_000
        while not station.isconnected():
            if native_core.monotonic_us() >= until:
                raise RuntimeError('standby trial failed to associate')
            time.sleep_ms(20)
        mirror = TlsMirror.connect(endpoint, hostname, ca)
        try:
            telemetry = Telemetry(Peer(lambda: epoch), rate)
            until = native_core.monotonic_us() + 600_000
            while native_core.monotonic_us() < until:
                telemetry.publish(native_core.monotonic_us(), native_core.radio_state, mirror.offer)
                mirror.pump()
                time.sleep_ms(2)
            until = native_core.monotonic_us() + 100_000
            while mirror.pending and native_core.monotonic_us() < until:
                mirror.pump()
                time.sleep_ms(2)
            if mirror.dropped or mirror.pending or mirror.stream is None:
                raise RuntimeError('standby trial dropped a TLS frame')
        finally:
            mirror.close()
    finally:
        station.active(False)
    if station.active() or station.isconnected():
        raise RuntimeError('Wi-Fi still active after shutdown')


transmit(*phases[0])
standby_radio_off_us = native_core.monotonic_us()
deadline = standby_radio_off_us + 12_000_000
while not native_core.health()['standby_call_us']:
    if native_core.monotonic_us() >= deadline:
        raise RuntimeError('standby trigger was not observed')
    time.sleep_ms(10)
standby_wake_seen_us = native_core.monotonic_us()
transmit(*phases[1])
"""


def _require(test, message):
    if not test:
        raise RuntimeError(message)


def _reject_retired_requests(client, retired, stage):
    for frame in retired:
        client.wire.sendall(frame)
    try:
        client._receive_frame(monotonic() + _RETIRED_REPLY_TIMEOUT_S)
    except TimeoutError:
        return
    raise RuntimeError(f"retired session received a reply {stage} HELLO")


def _wake_session(client, version):
    old_session, sequence, capabilities = client.session, client.sequence, client.capabilities
    client.wait_for(link.STARTUP_DELIMITERS)
    retired = (link.encode(link.PING, old_session, sequence + 1, b"retired"),
               link.encode(motion.ARM, old_session, sequence + 2))
    _reject_retired_requests(client, retired, "before")
    _require(client.hello() == version and client.capabilities == capabilities,
             "device version or capabilities changed during standby")
    _reject_retired_requests(client, retired, "after")
    client.ping(b"fresh wake session")


def _utilization_window(start, end):
    elapsed = end["uptime_us"] - start["uptime_us"]
    call_time = end["light_sleep_call_us"] - start["light_sleep_call_us"]
    calls = (end["light_sleep_calls"] - start["light_sleep_calls"]) % (1 << 32)
    bits = start.get("task_runtime_counter_bits", 32)
    _require(bits in (32, 64) and bits == end.get("task_runtime_counter_bits", 32),
             "inconsistent task runtime counter width")
    counter_period = 1 << bits
    _require(0 < elapsed < counter_period and 0 <= call_time <= elapsed, "invalid sleep profiling interval")
    mixed = bool(calls or call_time or start["idle_sample_overlaps_sleep"] or end["idle_sample_overlaps_sleep"])
    result = {"elapsed_us": elapsed, "standby_call_us": call_time, "standby_calls": calls,
              "mixed_with_sleep_call": mixed, "awake_busy_percent": None}
    if mixed:
        return result
    idle = [(end[key] - start[key]) % counter_period for key in ("idle0_us", "idle1_us")]
    result["idle_counter_delta_us"] = idle
    # A running idle slice can be credited after an endpoint was sampled.
    result["awake_busy_percent"] = [100 * (elapsed - value) / elapsed if value <= elapsed else None for value in idle]
    return result


def _check_sleep_profile(console, link_elapsed, health):
    _require(health["light_sleep_calls"] == 1 and not health["idle_sample_overlaps_sleep"]
             and 0 <= link_elapsed - health["light_sleep_call_us"] < 10000,
             f"native Link sleep was not recorded once: {health}")
    samples = _raw(console, """import json, machine, native_core, time

def capture():
    health = native_core.health()
    values = {key: health[key] for key in ('uptime_us', 'idle0_us', 'idle1_us', 'light_sleep_calls',
                                          'idle_sample_overlaps_sleep', 'light_sleep_call_us')}
    values['task_runtime_counter_bits'] = health.get('task_runtime_counter_bits', 32)
    return values

def awake_work():
    end = time.ticks_add(time.ticks_ms(), 160)
    while time.ticks_diff(end, time.ticks_ms()) > 0:
        for i in range(250):
            value = i * 17
        time.sleep_ms(15)

start = capture()
awake_work()
before = capture()
machine.lightsleep(120)
after = capture()
awake_work()
end = capture()
print(json.dumps([start, before, after, end]))
""", "awake and explicit sleep utilization")
    awake_before, mixed, awake_after = [_utilization_window(a, b) for a, b in zip(samples, samples[1:])]
    _require(mixed["mixed_with_sleep_call"] and mixed["standby_calls"] == 1
             and 100000 <= mixed["standby_call_us"] <= 160000 and mixed["awake_busy_percent"] is None,
             f"MicroPython light sleep was counted as awake time: {mixed}")
    for window in (awake_before, awake_after):
        vm_busy = window["awake_busy_percent"][1] if window["awake_busy_percent"] is not None else None
        _require(window["standby_calls"] == 0 and vm_busy is not None and 0 <= vm_busy < 100,
                 f"invalid awake profile for the MicroPython core: {window}")
    return {"native_standby_call_us": health["light_sleep_call_us"], "awake_before": awake_before,
            "mixed": mixed, "awake_after": awake_after}


def _trial(console, uart, report, connected=None):
    client = Probe(console)
    client.wait_for(link.STARTUP_DELIMITERS)
    version = client.hello()
    _require(client.capabilities & motion.CAPABILITY, "standby image lacks the emulated control authority")
    if connected is not None:
        ready, receiver = connected
        if not ready.wait(13):
            if receiver.done():
                receiver.result()
            raise RuntimeError("initial TLS session did not finish")
        # Allow the guest to stop its station after closing TLS. Verify the
        # guest's radio-off timestamp against the pre-sleep Link STATUS below.
        sleep(0.1)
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
    if connected is not None:
        try:
            tls = receiver.result(timeout=13)
        except TimeoutError as error:
            raise RuntimeError("TLS telemetry did not finish after wake") from error
    enter_maintenance(client, report)
    _enter_raw(console)
    result, stack, motion_state, health = _raw(console, """import json, native_core, native_motion
status = native_core.health()
print(json.dumps([[status[key] for key in ('standby_result', 'standby_wake', 'standby_call_us', 'standby_disarmed')],
                  status.get('min_link_stack_bytes'), native_motion.health(),
                  {key: status[key] for key in ('light_sleep_calls', 'idle_sample_overlaps_sleep', 'light_sleep_call_us')
                   if key in status}]))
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
                  disarmed_before_hello=disarmed, retired_session_rejected=True, retired_arm_rejected=True,
                  correlated_pings=128)
    if stack is not None:
        report["min_link_stack_bytes"] = stack

    if not uart and health:
        report["sleep_profile"] = _check_sleep_profile(console, elapsed, health)

    if connected is not None:
        off, wake = _raw(console, """import json
print(json.dumps([standby_radio_off_us, standby_wake_seen_us]))
""", "Connected radio standby diagnostics")
        _require(tls[0]["last_state_us"] <= off <= before * 1000
                 and before * 1000 + elapsed <= wake <= tls[1]["first_state_us"],
                 f"TLS sessions did not bracket radio shutdown and timer wake: {off}, {before}, {wake}, {tls}")
        report.update(tls_before=tls[0], tls_after=tls[1], radio_off_us=off, wake_seen_us=wake)
    elif not uart:
        send_program(console, """import machine
machine.RTC().memory(b'openmbot-wake')
machine.deepsleep(80)
""")
        _wake_session(client, version)
        enter_maintenance(client, {})
        _enter_raw(console)
        deep = _raw(console, """import json, machine, native_core, native_motion
print(json.dumps([machine.reset_cause() == machine.DEEPSLEEP_RESET,
                  machine.wake_reason() == machine.TIMER_WAKE,
                  machine.RTC().memory() == b'openmbot-wake', native_core.health()['startup_disarmed'],
                  native_motion.health()[5] == 0]))
""", "deep-sleep wake diagnostics")
        _require(deep == [True] * 5, f"deep-sleep timer, RTC memory or startup disarm check failed: {deep}")
        report["deep_timer"] = {"booted": True, "rtc_memory_retained": True, "retired_session_rejected": True,
                                "retired_arm_rejected": True, "disarmed_before_hello": True,
                                "disarmed_in_maintenance": True}
        if "sleep_profile" in report:
            counters = _raw(console, """import native_core
health = native_core.health()
print(json.dumps([health['light_sleep_calls'], health['light_sleep_call_us']]))
""", "sleep accounting after reboot")
            _require(counters == [0, 0], f"sleep counters survived deep-sleep boot: {counters}")
            report["sleep_profile"]["deep_sleep_started_new_profile"] = True


def _stage_connected(directory, flash, port, ca):
    now = datetime.now(timezone.utc)
    settings = {"clock": (now.year, now.month, now.day, now.weekday(), now.hour, now.minute, now.second, 0),
                "ssid": _SSID, "password": _PASSWORD, "endpoint": (_GATEWAY, port), "hostname": _HOSTNAME,
                "ca": ca, "phases": _CONNECTED_PHASES}
    startup = directory / "main.py"
    startup.write_text("".join(f"{key} = {value!r}\n" for key, value in settings.items()) + _CONNECTED_STARTUP)
    subprocess.run(["mcopy", "-o", "-i", f"{flash}@@0x610000", str(startup), "::main.py"],
                   check=True, capture_output=True, timeout=8)


def _run(emulator, directory, source, uart, report, connected=None):
    flash = directory / "flash.bin"
    shutil.copyfile(source, flash)
    with socket.socket() as reserve:
        reserve.bind(("127.0.0.1", 0))
        address = reserve.getsockname()
    net = "user,net=10.62.0.0/24" if connected is not None else "user,restrict=yes"
    command = [emulator, "--chip", "esp32", "--firmware", str(flash), "--psram-size", "4M",
               "--net", net, "--uart-tcp", "%s:%d" % address, "--timeout", "35s"]
    trial = None
    if connected is not None:
        ca, port, ready, receiver = connected
        _stage_connected(directory, flash, port, ca)
        command.extend(("--wifi-ssid", _SSID, "--wifi-password", _PASSWORD, "--wifi-auth", "wpa2-psk"))
        trial = ready, receiver
    environment = dict(os.environ, ESP_EMU_DISABLE_AUTOUPDATES="1", NO_COLOR="1")
    with (directory / "emulator.log").open("wb") as log, subprocess.Popen(
        command, cwd=directory, env=environment, stdin=subprocess.DEVNULL, stdout=log, stderr=log,
    ) as process:
        try:
            with _connect(address, process) as console:
                console.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
                _trial(console, uart, report, trial)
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
    parser.add_argument("--require-sleep-profile", action="store_true", help="require awake and sleep accounting")
    parser.add_argument("--flash", required=True, type=Path, help="8 MiB emulated Core image with the standby witness")
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--require-uart", action="store_true", help="require UART0 as the reported wake source")
    mode.add_argument("--connected", action="store_true", help="verify Wi-Fi and TLS restart after timer light sleep")
    args = parser.parse_args()
    report = {"passed": False}
    try:
        emulator = shutil.which(args.emulator)
        if emulator is None or args.flash.stat().st_size != 8 * 1024 * 1024:
            raise ValueError("the witness requires ESP Emulator and an 8 MiB Core flash image")
        report["flash_sha256"] = hashlib.sha256(args.flash.read_bytes()).hexdigest()
        emulator = str(Path(emulator).resolve())
        with TemporaryDirectory(prefix="mbot-standby-") as name:
            if args.connected:
                directory = Path(name)
                context, ca, _ = _certificates(directory)
                ready = Event()
                report["connected_timer"] = {}
                with ThreadPoolExecutor(1) as pool, socket.socket() as listener:
                    listener.bind(("127.0.0.1", 0))
                    listener.listen(1)
                    listener.settimeout(13)
                    receiver = pool.submit(_receive, listener, context, check_rejection=False,
                                           phases=_CONNECTED_PHASES, on_phase=ready.set)
                    port = listener.getsockname()[1]
                    _run(emulator, directory, args.flash, False, report["connected_timer"], (ca, port, ready, receiver))
            else:
                for case, uart in (("timer", False), ("uart_preamble", True)):
                    directory = Path(name) / case
                    directory.mkdir()
                    report[case] = {}
                    _run(emulator, directory, args.flash, uart, report[case])
        _require(not args.require_uart or report["uart_preamble"]["wake_cause"] == "uart",
                 "preamble test returned through the RTC timer fallback")
        timer = report["connected_timer" if args.connected else "timer"]
        _require(not args.require_sleep_profile or "sleep_profile" in timer, "sleep profiling is disabled")
        report["passed"] = True
    except (OSError, RuntimeError, ValueError, subprocess.SubprocessError) as error:
        report["error"] = str(error)
    print(json.dumps(report, indent=2))
    return 0 if report["passed"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
