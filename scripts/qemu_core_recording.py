"""Verify the Core recording trial with disposable flash and a virtual mBuild bus."""

import argparse
from concurrent.futures import ThreadPoolExecutor
from contextlib import ExitStack
import json
from pathlib import Path
from select import select
import shutil
from tempfile import TemporaryDirectory
from threading import Event
from time import monotonic, sleep

from openmbot.sim import Robot, Room
from openmbot.virtual_mbuild import Mbot2Peer
from scripts.core_recording import RECORD, collect_pages, encode_archive, replay
from scripts.probe_link_qemu import enter_maintenance
from scripts.qemu_console import boot_qemu, connect_uart
from scripts.qemu_core_probe import _enter_raw, _raw
from scripts.qemu_mbuild_smoke import _FLASH_SIZE, _RANGE_REQUEST, _read_mbuild_query, _start_link_probe


_REPL = """import json, binascii, native_recording as rec
def page(first, limit, tail):
    start, data = rec.page(first, limit, tail)
    print(json.dumps([start, binascii.hexlify(data).decode()]))
print(json.dumps(rec.status()))
"""
_RING_CAPACITY = 4096
_FAULT_CAPACITY = 32
_RECORD_PERIOD_MS = 20
_LINK_WRAP_WINDOW_MS = _RING_CAPACITY * _RECORD_PERIOD_MS + 3000


def _require(passed, message):
    if not passed:
        raise RuntimeError(message)


def _await(predicate, peer, seconds, message):
    deadline = monotonic() + seconds
    while monotonic() < deadline:
        if peer.done():
            peer.result()
            raise RuntimeError("virtual mBuild peer stopped")
        if predicate():
            return
        sleep(0.10)
    raise RuntimeError(message)


def _fill_over_link(probe, silence, peer, report):
    start = probe.status()["ticks_ms"]
    previous_tick, pings = start, 0
    deadline = monotonic() + 130

    def poll():
        nonlocal previous_tick, pings
        if peer.done():
            peer.result()
            raise RuntimeError("virtual mBuild peer stopped")
        released = monotonic()
        _require(released < deadline, "native Link did not reach the recorder wrap window")
        probe.ping(pings.to_bytes(4, "little"))
        sonar = probe.range_state()["range_m"]
        tick = probe.status()["ticks_ms"]
        _require(tick > previous_tick, "native Link clock did not advance during recording")
        previous_tick = tick
        pings += 1
        sleep(max(0, released + 0.05 - monotonic()))
        return sonar, tick

    def hold_sonar(expected):
        first = None
        deadline = monotonic() + 4
        while monotonic() < deadline:
            actual, tick = poll()
            if actual != expected:
                first = None
            elif first is None:
                first = tick
            elif tick - first >= 2 * _RECORD_PERIOD_MS:
                return
        raise RuntimeError(f"Link did not sustain the expected sonar observation {expected}")

    for cycle in range(_FAULT_CAPACITY + 1):
        silence.set()
        hold_sonar(None)
        if cycle == 0:
            wheels = probe.encoder_state()
            _require(wheels["left_encoder_rad"] == wheels["right_encoder_rad"] == 0.0
                     and probe.battery_state()["battery_percent"] == 48,
                     "the sonar outage disturbed other native Link sensors")
        silence.clear()
        hold_sonar(1.5)

    probe.wire.sendall(b"\0" + b"\x7f" * 512 + b"\0")
    sleep(0.10)
    while previous_tick < start + _LINK_WRAP_WINDOW_MS:
        poll()
    hold_sonar(1.5)
    report["link_while_recording"] = {
        "start_us": start * 1000, "last_status_us": previous_tick * 1000,
        "tagged_pings": pings, "sonar_loss_and_recovery_cycles": _FAULT_CAPACITY + 1,
    }


def _record(console, initial, report, peer):

    def read_page(first, limit, tail):
        cursor, text = _raw(console, f"page({first},{limit},{tail})\n", "recording page")
        return cursor, bytes.fromhex(text)

    capacity, fault_capacity = initial[2], initial[5]
    _require((capacity, fault_capacity) == (_RING_CAPACITY, _FAULT_CAPACITY), "unexpected recording capacity")
    active = report["link_while_recording"]
    for label, cursor, tail in (("ring", capacity, False), ("fault_tail", fault_capacity, True)):
        first_wrapped, page = read_page(cursor, 1, tail)
        _require(first_wrapped == cursor and len(page) == RECORD.size, f"missing first wrapped {label} record")
        row = RECORD.unpack(page)
        _require(active["start_us"] <= row[0] <= active["last_status_us"], f"{label} wrap fell outside native Link")
        active[f"{label}_wrap_us"] = row[0]
        if not tail:
            _require(row[-1] > 0, "ring did not record the Link overflow before wrapping")
            active["link_rx_drops_at_wrap"] = row[-1]

    slow_cursor = 0
    resumed, page = read_page(slow_cursor, 8, False)
    _require(resumed > slow_cursor and len(page) == 8 * RECORD.size, "slow export lost its cursor")
    next_cursor = resumed + len(page) // RECORD.size
    overtake = {"first_cursor": resumed, "next_requested_cursor": next_cursor}

    def read_slow_page(cursor, limit, tail):
        if cursor == slow_cursor:
            return resumed, page
        if cursor == next_cursor:
            _await(lambda: _raw(console, "print(rec.status()[3])", "recorder progress during host pause")
                   > cursor + capacity, peer, 4, "recorder did not overtake the paused export")
        actual, values = read_page(cursor, limit, tail)
        if cursor == next_cursor:
            _require(actual > cursor and values, "resumed export did not observe a retired cursor")
            overtake["first_retained_cursor_on_resume"] = actual
        return actual, values

    try:
        collect_pages(read_slow_page, slow_cursor, next_cursor + 8)
    except ValueError as error:
        if str(error) != "the Core recording overtook the export":
            raise
    else:
        raise RuntimeError("export silently continued after the recorder overtook its cursor")

    _, _, _, end, gaps, _, fault_end = _raw(console, "print(json.dumps(rec.status()))\n", "recording status")
    _, last = read_page(end - 1, 1, False)
    _require(RECORD.unpack(last)[1] + 1 == end + gaps, "missing slots disagree with the gap counter")
    _require(fault_end > fault_capacity, "fault tail did not wrap")
    first, records = collect_pages(read_page, end - capacity, end)
    _require(first >= overtake["first_retained_cursor_on_resume"], "export retry used a retired cursor")
    overtake["retry_first_cursor"] = first
    fault_first, tail = collect_pages(read_page, fault_end - fault_capacity, fault_end, tail=True)
    archive = encode_archive(first, records, fault_first, tail, gaps)
    replayed = replay(archive)
    _require(replayed["records"] >= capacity - 16, "export did not read the wrapped ring")
    _require(replayed["fault_records"] == fault_capacity and replayed["fault_mask"] & 8,
             "fault tail lost the sonar failure")
    report.update(
        ring_bytes=capacity * RECORD.size, written_at_fence=end,
        retired_records_at_fence=end - capacity, retired_faults_at_fence=fault_end - fault_capacity,
        resumed_after_slow_host=resumed, slow_host_skipped_records=resumed - slow_cursor, replay=replayed,
        slow_host_export_overtaken=overtake,
    )
    return archive


def _run(qemu, directory, report, *, allocation_failure):
    stop, silence = Event(), Event()
    with ExitStack() as context:
        process = context.enter_context(boot_qemu(qemu, directory, uart2=True))
        console = context.enter_context(connect_uart(directory / "console.sock", process))
        bus = context.enter_context(connect_uart(directory / "mbuild.sock", process))

        def serve():
            shield = Mbot2Peer(Robot(room=Room(max_x_m=1.5)))
            while not stop.is_set():
                if select((bus,), (), (), 0.1)[0]:
                    request = _read_mbuild_query(bus)
                    if request != _RANGE_REQUEST or not silence.is_set():
                        reply = shield.feed(request)
                        _require(reply, "virtual mBuild peer received an unrecognized request")
                        bus.sendall(reply)

        with ThreadPoolExecutor(max_workers=1) as pool:
            peer = pool.submit(serve)
            try:
                probe = _start_link_probe(console, report)
                probe.ping(b"recording probe")
                _await(lambda: probe.range_state()["range_m"] == 1.5, peer, 4,
                       "Link stopped receiving sonar telemetry")
                if not allocation_failure:
                    _fill_over_link(probe, silence, peer, report)
                enter_maintenance(probe, report)
                _enter_raw(console)
                initial = _raw(console, _REPL, "recording REPL initialization")
                _require(initial[0] == 1 and initial[1] != allocation_failure,
                         "recorder state disagrees with the build under test")
                if allocation_failure:
                    summary = _raw(console, """import time, native_core
before = native_core.sonar()[2]
time.sleep_ms(350)
try:
    rec.page(0, 1, False)
except RuntimeError:
    print(json.dumps([before, native_core.sonar()[2], rec.status()[3]]))
""", "failed allocator isolation")
                    _require(summary[1] > summary[0] and summary[2] == 0,
                             "allocation failure disturbed native acquisition")
                    report["allocator_failure_isolated"] = True
                    return None
                return _record(console, initial, report, peer)
            finally:
                stop.set()
                peer.result(timeout=3)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--qemu", required=True, help="Espressif qemu-system-xtensa executable")
    parser.add_argument("--flash", required=True, type=Path, help="prepared disposable 8 MiB emulated flash")
    parser.add_argument("--allocation-failure", action="store_true", help="expect the allocator failure build")
    parser.add_argument("--expect-gap", action="store_true", help="require a skipped slot in the exported records")
    parser.add_argument("--output", type=Path, help="optional archive destination for an enabled recorder")
    args = parser.parse_args()
    report = {"passed": False}
    try:
        qemu = shutil.which(args.qemu)
        if qemu is None or args.flash.stat().st_size != _FLASH_SIZE:
            raise ValueError("Espressif QEMU and an 8 MiB emulated flash file are required")
        base = args.flash.read_bytes()
        with TemporaryDirectory(prefix="mbot-record-") as work:
            directory = Path(work)
            (directory / "flash.bin").write_bytes(base)
            archive = _run(qemu, directory, report, allocation_failure=args.allocation_failure)
        _require(args.flash.read_bytes() == base, "source flash image changed")
        if args.expect_gap:
            _require(archive is not None and report["replay"]["gap_slots_in_records"] > 0,
                     "the export contains no skipped scheduler slots")
        if archive is not None and args.output is not None:
            with args.output.open("xb") as file:
                file.write(archive)
        report["passed"] = True
    except (OSError, RuntimeError, ValueError) as error:
        report["error"] = str(error)
    print(json.dumps(report, indent=2))
    return 0 if report["passed"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
