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
def last_status():
    cur = rec.status()[3]
    return rec.page(max(0, cur-1), 1, False)[1]
print(json.dumps(rec.status()))
"""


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


def _record(console, silence, peer, initial, report):
    def status():
        return _raw(console, "print(json.dumps(rec.status()))\n", "recording status")

    def read_page(first, limit, tail):
        cursor, text = _raw(console, f"page({first},{limit},{tail})\n", "recording page")
        return cursor, bytes.fromhex(text)

    def sonar_state():
        encoded = _raw(console, "print(json.dumps(binascii.hexlify(last_status()).decode()))\n",
                       "recorded sonar validity")
        return (RECORD.unpack(bytes.fromhex(encoded))[-3] >> 6) & 3 if encoded else 0

    capacity, slow_cursor, fault_capacity = initial[2], initial[3], initial[5]
    _require((capacity, fault_capacity) == (4096, 32), "unexpected recording capacity")
    _await(lambda: sonar_state() == 1, peer, 3, "recording missed fresh sonar")
    for _ in range(fault_capacity + 1):
        silence.set()
        _await(lambda: sonar_state() == 2, peer, 3, "recording missed sonar loss")
        silence.clear()
        _await(lambda: sonar_state() == 1, peer, 3, "recording missed sonar recovery")

    _await(lambda: status()[3] >= slow_cursor + capacity + 12, peer, 115, "recording did not wrap")
    resumed, page = read_page(slow_cursor, 8, False)
    _require(resumed > slow_cursor and len(page) == 8 * RECORD.size, "slow export lost its cursor")
    _, _, _, end, gaps, _, fault_end = status()
    _, last = read_page(end - 1, 1, False)
    _require(RECORD.unpack(last)[1] + 1 == end + gaps, "missing slots disagree with the gap counter")
    _require(fault_end > fault_capacity, "fault tail did not wrap")
    first, records = collect_pages(read_page, end - capacity, end)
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
                return _record(console, silence, peer, initial, report)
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
