"""Compare native Link and VM load with and without emulated Connected TLS telemetry."""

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
from time import monotonic, perf_counter_ns, sleep

from openmbot import link
from scripts.espemu_connected_probe import (
    _GATEWAY, _HOSTNAME, _PASSWORD, _RATES, _SSID, _certificates, _connect, _receive,
)
from scripts.probe_link_qemu import Probe, enter_maintenance
from scripts.qemu_core_probe import _enter_raw, _raw
from scripts.qemu_managed_motion import check_placement


_RECOVERY_PHASES = ((50, 51), (50, 52))
_ABORT_AT = (_RECOVERY_PHASES[0][1], _RECOVERY_PHASES[0][0] // 2)
_OFFLINE_HOLD_MS = 800
_SLOW_PEER = {"rate": 50, "epoch": 53, "pause_s": 10, "duration_us": 18_000_000,
              "primer_bytes": 248, "primer_limit": 8192}
_GUEST = """
import gc, machine, native_core, native_motion, native_recording, network, time
from connected import Peer, Telemetry
from connected_board import TlsMirror

machine.RTC().datetime(clock)
station = network.WLAN(network.WLAN.IF_STA)
station.active(True)

def associate():
    station.connect(ssid, password)
    for _ in range(120):
        if station.isconnected():
            return station.config('channel')
        time.sleep_ms(100)
    raise RuntimeError('virtual station did not associate')

channel = associate()

def snapshot():
    return (native_core.health(), native_motion.health(), native_motion.timing(),
            native_recording.status(), gc.mem_free())

reports = []
for rate in rates:
    for enabled in (False, True):
        telemetry = Telemetry(Peer(lambda: rate), rate)
        mirror = TlsMirror.connect(endpoint, hostname, ca) if enabled else None
        offered = 0
        def observe(packet):
            global offered
            offered += 1
            if mirror:
                mirror.offer(packet)
        before = snapshot()
        start = native_core.monotonic_us()
        next_work = start
        loops = acc = 0
        try:
            while native_core.monotonic_us() < start + 1500000:
                now = native_core.monotonic_us()
                telemetry.publish(now, native_core.radio_state, observe)
                if mirror:
                    mirror.pump()
                if now >= next_work:
                    next_work = now + 20000
                    for i in range(150):
                        acc = (17 * acc + i) & 65535
                    arr = [bytearray(512) for _ in range(12)]
                    gc.collect()
                    loops += 1
                time.sleep_ms(2)
            stop = native_core.monotonic_us()
            after = snapshot()
            if mirror:
                deadline = stop + 200000
                while mirror.pending and native_core.monotonic_us() < deadline:
                    mirror.pump()
                    time.sleep_ms(2)
            reports.append({'offered_hz': rate, 'tls': enabled, 'start_us': start, 'stop_us': stop,
                            'offered': offered, 'skipped': telemetry.skipped, 'vm_work_units': loops,
                            'drops': mirror.dropped if mirror else 0,
                            'drained': not mirror or (mirror.stream is not None and not mirror.pending),
                            'before': before, 'after': after})
        finally:
            if mirror:
                mirror.close()

def recovery_stream(rate, epoch, duration_us):
    telemetry = Telemetry(Peer(lambda: epoch), rate)
    mirror = TlsMirror.connect(endpoint, hostname, ca)
    offered = 0
    def observe(packet):
        nonlocal offered
        offered += 1
        mirror.offer(packet)
    start = native_core.monotonic_us()
    try:
        while mirror.stream is not None and native_core.monotonic_us() < start + duration_us:
            telemetry.publish(native_core.monotonic_us(), native_core.radio_state, observe)
            mirror.pump()
            time.sleep_ms(2)
        stop = native_core.monotonic_us()
        deadline = stop + 200000
        while mirror.pending and native_core.monotonic_us() < deadline:
            mirror.pump()
            time.sleep_ms(2)
        return {'start_us': start, 'stop_us': stop, 'closed': mirror.stream is None, 'offered': offered,
                'drops': mirror.dropped, 'pending': len(mirror.pending), 'skipped': telemetry.skipped}
    finally:
        mirror.close()

before = recovery_stream(*recovery_phases[0], 5000000)
if not before['closed'] or not before['drops'] or before['pending']:
    raise RuntimeError('active TLS connection did not retire after peer reset')
station.disconnect()
for _ in range(50):
    if not station.isconnected():
        break
    time.sleep_ms(20)
else:
    raise RuntimeError('virtual station did not disconnect')
offline_before = snapshot()
offline_start = native_core.monotonic_us()
time.sleep_ms(offline_hold_ms)
offline_stop = native_core.monotonic_us()
offline_after = snapshot()
if station.isconnected():
    raise RuntimeError('virtual station reconnected during the offline window')
if associate() != channel:
    raise RuntimeError('virtual station changed channels on reconnect')
associated = native_core.monotonic_us()
after = recovery_stream(*recovery_phases[1], 1500000)
recovery = {'before': before, 'after': after, 'offline_before': offline_before, 'offline_after': offline_after,
            'offline_start_us': offline_start, 'offline_stop_us': offline_stop, 'associated_us': associated,
            'channel': channel}

def slow_reader_trial(settings):
    mirror = TlsMirror.connect(endpoint, hostname, ca)
    primers = offered = first_drop = last_drop = 0
    primer = bytes(settings['primer_bytes'])
    telemetry = Telemetry(Peer(lambda: settings['epoch']), settings['rate'])

    def observe(packet):
        nonlocal offered
        offered += 1
        mirror.offer(packet)

    try:
        # Prefill emulator and TCP buffers that can absorb an ordinary 50 Hz stream.
        started = native_core.monotonic_us()
        pending_since = None
        while primers < settings['primer_limit'] and native_core.monotonic_us() < started + 9000000:
            mirror.pump()
            now = native_core.monotonic_us()
            if not mirror.pending:
                pending_since = None
                mirror.offer(primer)
                primers += 1
            elif pending_since is None:
                pending_since = now
            elif now - pending_since >= 100000:
                break
            time.sleep_ms(1)
        else:
            raise RuntimeError('TLS priming did not reach backpressure')

        before = snapshot()
        start = native_core.monotonic_us()
        peak = len(mirror.pending)
        while native_core.monotonic_us() < start + settings['duration_us']:
            now = native_core.monotonic_us()
            previous = mirror.dropped
            telemetry.publish(now, native_core.radio_state, observe)
            mirror.pump()
            peak = max(peak, len(mirror.pending))
            if mirror.dropped > previous:
                if not first_drop:
                    first_drop = now
                last_drop = now
            time.sleep_ms(2)
        stop = native_core.monotonic_us()
        after = snapshot()
        while mirror.pending and native_core.monotonic_us() < stop + 500000:
            mirror.pump()
            time.sleep_ms(2)
        return {'before': before, 'after': after, 'start_us': start, 'stop_us': stop,
                'first_drop_us': first_drop, 'last_drop_us': last_drop,
                'primers': primers, 'offered': offered, 'drops': mirror.dropped,
                'skipped': telemetry.skipped, 'max_pending_bytes': peak,
                'drained': mirror.stream is not None and not mirror.pending}
    finally:
        mirror.close()

slow_reader = slow_reader_trial(slow_peer) if slow_peer else None
station.active(False)
"""


def _stage(working, flash, port, ca, slow_peer=None):
    image = working / "flash.bin"
    shutil.copyfile(flash, image)
    utc = datetime.now(timezone.utc)
    settings = {"clock": (utc.year, utc.month, utc.day, utc.weekday(), utc.hour, utc.minute, utc.second, 0),
                "ssid": _SSID, "password": _PASSWORD, "endpoint": (_GATEWAY, port),
                "hostname": _HOSTNAME, "ca": ca, "rates": _RATES, "recovery_phases": _RECOVERY_PHASES,
                "offline_hold_ms": _OFFLINE_HOLD_MS, "slow_peer": slow_peer}
    files = {"main.py": "import connected_load\n",
             "connected_load.py": "".join(f"{key} = {value!r}\n" for key, value in settings.items()) + _GUEST}
    for name, program in files.items():
        path = working / name
        path.write_text(program)
        subprocess.run(["mcopy", "-o", "-i", f"{image}@@0x610000", str(path), f"::{name}"],
                       check=True, capture_output=True, timeout=8)
    return image


def _percentiles(samples):
    ordered = sorted(samples)
    return {**{f"p{p}": ordered[(len(ordered) * p + 99) // 100 - 1] for p in (50, 95, 99)},
            "max": ordered[-1]}


def _summarize(row, pings):
    health, control, timing, recording, _ = row.pop("before")
    end_health, end_control, end_timing, end_recording, gc_free = row.pop("after")
    start, stop = row["start_us"], row["stop_us"]
    timed = [rtt for before, after, rtt, _ in pings if start <= before and after <= stop]
    if (len(timed) < 10 or not (control[0] and end_control[0])
            or control[5:7] != [0, False] or end_control[5:7] != [0, False]
            or end_control[2] <= control[2] or not recording[1] or end_recording[3] <= recording[3]
            or not row["drained"] or row["vm_work_units"] < 15):
        raise RuntimeError(f"Link or native services made insufficient progress in {row}")
    width = timing["jitter_bin_us"]
    bins = [after - before for before, after in zip(timing["jitter_bins"], end_timing["jitter_bins"], strict=True)]
    # The overflow interval uses the cumulative peak as an upper bound.
    intervals = [(index * width, end_timing["max_abs_jitter_us"] if index == len(bins) - 1 else
                  min((index + 1) * width - 1, end_timing["max_abs_jitter_us"]))
                 for index, count in enumerate(bins) for _ in range(count)]
    if not intervals or end_health["attempts"] <= health["attempts"]:
        raise RuntimeError(f"control or acquisition counters did not advance in {row}")
    counters = ("idle0_us", "idle1_us", "vm_cpu_us", "acquisition_cpu_us", "control_cpu_us",
                "link_cpu_us", "recorder_cpu_us", "odometry_cpu_us", "deadline_misses", "link_rx_drops",
                "link_tx_drops", "link_dispatches")
    row.update(
        link_round_trips=len(timed), link_rtt_us=_percentiles(timed), control_abs_jitter_bounds_us=_percentiles(intervals),
        missed_control_periods=end_control[4] - control[4], min_internal_heap_bytes=end_health["min_internal_heap_bytes"],
        gc_free_bytes=gc_free, captured_records=end_recording[3] - recording[3],
        skipped_recording_slots=end_recording[4] - recording[4],
        deltas={key: (end_health[key] - health[key]) % (1 << 32) for key in counters},
    )


def _summarize_recovery(recovery, pings, streams):
    dropped, resumed = streams
    before, after = recovery["before"], recovery["after"]
    start, stop, associated = (recovery[key] for key in ("offline_start_us", "offline_stop_us", "associated_us"))
    health, control, _, recording, _ = recovery.pop("offline_before")
    end_health, end_control, _, end_recording, _ = recovery.pop("offline_after")
    timed = [rtt for request, reply, rtt, _ in pings if start <= request and reply <= stop]
    sessions = {session for request, reply, _, session in pings
                if before["start_us"] <= request and reply <= after["stop_us"]}
    if (len(sessions) != 1 or not any(before["start_us"] <= request and reply <= before["stop_us"]
                                     for request, reply, _, _ in pings)
            or not any(after["start_us"] <= request and reply <= after["stop_us"]
                       for request, reply, _, _ in pings)):
        raise RuntimeError("one Link session did not span the TLS interruption and recovery")
    recovery.update(
        link_session_preserved=True, link_round_trips_offline=len(timed),
        link_rtt_us_offline=_percentiles(timed) if timed else None,
        offline_us=stop - start, reassociation_us=associated - stop,
        watchdog_healthy=bool(control[0] and end_control[0]),
        control_disarmed=control[5:7] == end_control[5:7] == [0, False],
        control_ticks_offline=end_control[2] - control[2], missed_control_periods_offline=end_control[4] - control[4],
        captured_records_offline=end_recording[3] - recording[3],
        skipped_recording_slots_offline=end_recording[4] - recording[4],
        acquisition_attempts_offline=end_health["attempts"] - health["attempts"],
        tls_before_reset=dropped, tls_after_reconnect=resumed,
    )
    progress = min(recovery["control_ticks_offline"], recovery["acquisition_attempts_offline"],
                   recovery["captured_records_offline"])
    if (len(timed) < 4 or stop - start < (_OFFLINE_HOLD_MS - 50) * 1000
            or not recovery["watchdog_healthy"] or not recovery["control_disarmed"] or progress <= 0
            or recovery["missed_control_periods_offline"] or not recording[1]
            or recovery["skipped_recording_slots_offline"]):
        raise RuntimeError(f"Link or local services did not continue while Wi-Fi was disconnected: {recovery}")
    timeline = (before["start_us"], dropped["first_state_us"], dropped["last_state_us"], before["stop_us"],
                start, stop, associated, after["start_us"], resumed["first_state_us"], resumed["last_state_us"],
                after["stop_us"])
    if (not before["closed"] or not before["drops"] or before["pending"]
            or dropped["received_states"] != _ABORT_AT[1] or timeline != tuple(sorted(timeline))
            or after["closed"] or after["pending"] or after["drops"] or after["skipped"]
            or after["offered"] != resumed["received_states"]):
        raise RuntimeError(f"TLS drop or recovery frames did not agree with the guest: {recovery}, {streams}")


def _summarize_slow_reader(row, pings, received, settings):
    health, control, _, recording, _ = row.pop("before")
    end_health, end_control, _, end_recording, _ = row.pop("after")
    start, stop = row["start_us"], row["stop_us"]
    first_drop, last_drop = row["first_drop_us"], row["last_drop_us"]
    sessions = {session for before, after, _, session in pings if start <= before and after <= stop}
    during = [rtt for before, after, rtt, _ in pings if first_drop <= before and after <= last_drop]
    recovered = sum(last_drop < before and after <= stop for before, after, _, _ in pings)
    if (not row["drained"] or not row["drops"] or not 0 < row["max_pending_bytes"] <= settings["primer_bytes"] + 2
            or row["primers"] != received["received_primers"]
            or row["offered"] != received["received_states"] + row["drops"]
            or not start <= first_drop <= last_drop < received["last_state_us"] <= stop
            or not start <= received["first_state_us"]):
        raise RuntimeError(f"TLS did not sustain backpressure and drain on the same connection: {row}, {received}")
    if (len(sessions) != 1 or len(during) < 4 or not recovered or not (control[0] and end_control[0])
            or control[5:7] != [0, False] or end_control[5:7] != [0, False]
            or not recording[1] or end_recording[3] <= recording[3] or end_control[2] <= control[2]
            or end_health["attempts"] <= health["attempts"]):
        raise RuntimeError(f"Link or local services did not continue under TLS backpressure: {row}")
    row.update(
        tls_receiver=received, link_round_trips_during_drops=len(during), link_rtt_us_during_drops=_percentiles(during),
        link_round_trips_after_drops=recovered, link_session_preserved=True,
        watchdog_healthy=True, control_disarmed=True, control_ticks=end_control[2] - control[2],
        missed_control_periods=end_control[4] - control[4], captured_records=end_recording[3] - recording[3],
        skipped_recording_slots=end_recording[4] - recording[4],
        acquisition_attempts=end_health["attempts"] - health["attempts"],
    )


def _run(emulator, working, flash, listener, receiver, ca, placement, matched_streams_done, slow_peer):
    image = _stage(working, flash, listener.getsockname()[1], ca, slow_peer)
    with socket.socket() as reserve:
        reserve.bind(("127.0.0.1", 0))
        address = reserve.getsockname()
    command = [emulator, "--chip", "esp32", "--firmware", str(image), "--psram-size", "4M",
               "--net", "user,net=10.62.0.0/24", "--uart-tcp", "%s:%d" % address,
               "--wifi-ssid", _SSID, "--wifi-password", _PASSWORD, "--wifi-auth", "wpa2-psk",
               "--timeout", "70s" if slow_peer else "45s"]
    env = dict(os.environ, ESP_EMU_DISABLE_AUTOUPDATES="1", NO_COLOR="1")
    report = {}
    with (working / "emulator.log").open("wb") as log, subprocess.Popen(
        command, cwd=working, env=env, stdin=subprocess.DEVNULL, stdout=log, stderr=log,
    ) as process:
        try:
            with _connect(address, process) as console:
                console.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
                probe = Probe(console)
                probe.wait_for(link.STARTUP_DELIMITERS)
                version = probe.hello()
                pings = []
                session_count = 1
                deadline = monotonic() + (60 if slow_peer else 35)
                while not receiver.done() and monotonic() < deadline:
                    release = monotonic()
                    before = probe.status()["ticks_ms"]
                    started = perf_counter_ns()
                    probe.ping(len(pings).to_bytes(4, "little"))
                    rtt = (perf_counter_ns() - started) // 1000
                    after = probe.status()["ticks_ms"]
                    # Bound each host RTT with guest timestamps on the same monotonic clock as the trial.
                    pings.append((before * 1000, (after + 1) * 1000, rtt, session_count))
                    if len(pings) % 20 == 0 and not matched_streams_done.is_set():
                        if probe.hello() != version:
                            raise RuntimeError("Link version changed during telemetry")
                        session_count += 1
                    sleep(max(0, release + 0.05 - monotonic()))
                tls = receiver.result(timeout=3)
                enter_maintenance(probe, {})
                _enter_raw(console)
                rows, recovery, slow_reader = _raw(
                    console, "import json, connected_load as load; "
                    "print(json.dumps([load.reports, load.recovery, load.slow_reader]))", "Connected load results",
                )
                if placement:
                    check_placement(console, placement, report)
        finally:
            if process.poll() is None:
                process.terminate()
                try:
                    process.wait(timeout=2)
                except subprocess.TimeoutExpired:
                    process.kill()
                    process.wait(timeout=2)
    if [(row["offered_hz"], row["tls"]) for row in rows] != [(r, t) for r in _RATES for t in (False, True)]:
        raise RuntimeError("guest did not complete the matching telemetry windows")
    for row in rows:
        _summarize(row, pings)
    for row, received in zip(rows[1::2], tls[:len(_RATES)], strict=True):
        if (row["offered"] != received["received_states"] + row["drops"]
                or not row["start_us"] <= received["first_state_us"] <= received["last_state_us"] <= row["stop_us"]):
            raise RuntimeError(f"TLS frames did not agree with the guest window: {row}, {received}")
        row["tls_receiver"] = received
    recovery_end = len(_RATES) + len(_RECOVERY_PHASES)
    _summarize_recovery(recovery, pings, tls[len(_RATES):recovery_end])
    if slow_peer:
        _summarize_slow_reader(slow_reader, pings, tls[recovery_end], slow_peer)
        report["slow_tls_peer"] = slow_reader
    return {**report, "micropython_version": version, "correlated_pings": len(pings),
            "link_sessions": session_count, "windows": rows, "wifi_recovery": recovery}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--emulator", required=True, help="Espressif ESP Emulator executable")
    parser.add_argument("--flash", required=True, type=Path, help="prepared, profiled Connected S1–S3 flash")
    parser.add_argument("--placement", choices=("S1", "S2", "S3"), help="verify this task and interrupt placement")
    parser.add_argument("--slow-tls-peer", action="store_true", help="verify Link while a loopback TLS reader stalls")
    args = parser.parse_args()
    report = {"passed": False}
    try:
        emulator = shutil.which(args.emulator)
        if emulator is None or args.flash.stat().st_size != 8 * 1024 * 1024:
            raise ValueError("the witness requires ESP Emulator and an 8 MiB emulated Connected flash image")
        report["emulator_version"] = subprocess.check_output(
            [emulator, "--version"], stderr=subprocess.DEVNULL, timeout=5, text=True,
        ).strip()
        report["flash_sha256"] = hashlib.sha256(args.flash.read_bytes()).hexdigest()
        with TemporaryDirectory(prefix="mbot-connected-load-") as directory, socket.socket() as listener:
            working = Path(directory)
            context, ca, _ = _certificates(working)
            slow_peer = _SLOW_PEER if args.slow_tls_peer else None
            if slow_peer:
                listener.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 1024)
            listener.bind(("127.0.0.1", 0))
            listener.listen(1)
            listener.settimeout(12)
            matched_streams_done = Event()
            completed = 0

            def on_phase():
                nonlocal completed
                completed += 1
                if completed == len(_RATES):
                    matched_streams_done.set()

            with ThreadPoolExecutor(1) as pool:
                phases = tuple((rate, rate) for rate in _RATES) + _RECOVERY_PHASES
                if slow_peer:
                    phases += ((slow_peer["rate"], slow_peer["epoch"]),)
                receiver = pool.submit(_receive, listener, context, check_rejection=False,
                                       phases=phases, on_phase=on_phase, abort_at=_ABORT_AT, slow_peer=slow_peer)
                try:
                    report.update(_run(str(Path(emulator).resolve()), working, args.flash, listener,
                                       receiver, ca, args.placement, matched_streams_done, slow_peer))
                finally:
                    listener.close()
        report["passed"] = True
    except (OSError, ValueError, RuntimeError, subprocess.SubprocessError) as error:
        report["error"] = str(error)
    print(json.dumps(report, indent=2))
    return 0 if report["passed"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
