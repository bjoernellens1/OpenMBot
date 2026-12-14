"""Verify the Core recording trial with disposable flash and a virtual mBuild bus."""

import argparse
from concurrent.futures import ThreadPoolExecutor
from contextlib import ExitStack
import hashlib
import json
from pathlib import Path
from select import select
import shutil
import subprocess
from tempfile import TemporaryDirectory
from threading import Event
from time import monotonic, sleep

from openmbot.sim import Robot, Room
from openmbot.virtual_mbuild import Mbot2Peer
from scripts.core_recording import RECORD, collect_pages, encode_archive, replay
from scripts.probe_link_qemu import enter_maintenance
from scripts.qemu_console import boot_qemu, connect_uart, read_console, read_program, send_program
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
_SNAPSHOT_HELPER = Path(__file__).resolve().parents[1] / "firmware/core/save_recording.py"
_FAT_OFFSET = 0x610000
_SNAPSHOT_BYTES = 48 + (128 + 32) * RECORD.size
_FAT_TIMEOUT_S = 120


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


def _save_snapshot(console):
    helper = _SNAPSHOT_HELPER.read_text(encoding="utf-8")
    send_program(console, helper + """
import errno, hashlib
for limit in (0, 129):
    try:
        native_recording.snapshot(limit)
    except ValueError:
        pass
    else:
        raise AssertionError('snapshot limit accepted')

real_open = open
class ShortWrite:
    def __init__(self, path, mode):
        self.file = real_open(path, mode)
    def __enter__(self):
        return self
    def __exit__(self, *exc):
        self.file.close()
    def write(self, data):
        return self.file.write(data[:64])
open = ShortWrite
try:
    save('/short.ombr')
except OSError as error:
    assert str(error) == 'short recording snapshot write'
else:
    raise AssertionError('short snapshot write was accepted')
finally:
    open = real_open
assert 'short.ombr' not in os.listdir('/')
assert 'short.ombr.part' not in os.listdir('/')

before = rec.status()[3]
size = save('/capture.ombr')
with open('/capture.ombr', 'rb') as saved:
    digest = hashlib.sha256(saved.read()).digest().hex()
try:
    save('/capture.ombr', 1)
except OSError as error:
    assert error.args[0] == errno.EEXIST
else:
    raise AssertionError('existing snapshot was replaced')
with open('/capture.ombr', 'rb') as saved:
    assert hashlib.sha256(saved.read()).digest().hex() == digest
assert 'capture.ombr.part' not in os.listdir('/')
print(json.dumps([size, digest, before, rec.status()[3]]))
""")
    return json.loads(read_program(console, "save bounded snapshot", timeout_s=_FAT_TIMEOUT_S))


def _interrupt_snapshot(qemu, directory):
    helper = _SNAPSHOT_HELPER.read_text(encoding="utf-8")
    with boot_qemu(qemu, directory) as process:
        with connect_uart(directory / "console.sock", process) as console:
            probe = _start_link_probe(console, {})
            probe.ping(b"interrupt snapshot")
            enter_maintenance(probe, {})
            _enter_raw(console)
            send_program(console, helper + """
import time
real_open = open
class InterruptedWrite:
    def __init__(self, path, mode):
        self.file = real_open(path, mode)
    def __enter__(self):
        return self
    def __exit__(self, *exc):
        self.file.close()
    def write(self, data):
        assert self.file.write(data[:64]) == 64
        self.file.flush()
        os.sync()
        print('snapshot prefix synced')
        while True:
            time.sleep_ms(100)
open = InterruptedWrite
save('/interrupted.ombr', 8)
""")
            read_console(console, b"snapshot prefix synced\r\n", "interrupted snapshot prefix",
                         timeout_s=_FAT_TIMEOUT_S)
            process.kill()
            process.wait(timeout=5)


def _readback_snapshot(qemu, directory, saved, report):
    size, digest, before, after = saved
    _require(size == _SNAPSHOT_BYTES and after > before, "unexpected bounded snapshot or stopped sampler")
    with boot_qemu(qemu, directory) as process:
        with connect_uart(directory / "console.sock", process) as console:
            probe = _start_link_probe(console, {})
            probe.ping(b"snapshot reboot")
            enter_maintenance(probe, {})
            _enter_raw(console)
            observed = _raw(console, """import json, os, hashlib
with open('/capture.ombr', 'rb') as snapshot:
    digest = hashlib.sha256(snapshot.read()).digest().hex()
paths = os.listdir('/')
prefix = os.stat('/interrupted.ombr.part')[6] if 'interrupted.ombr.part' in paths else None
print(json.dumps([os.stat('/capture.ombr')[6], digest, 'interrupted.ombr' in paths, prefix]))
""", "readback after cold boot")
            _require(observed[:2] == [size, digest], "prior snapshot changed after cold boot")
            _require(observed[2:] == [False, 64], "interrupted snapshot did not stay unpublished")
            helper = _SNAPSHOT_HELPER.read_text(encoding="utf-8")
            send_program(console, helper + """
import errno
with open('/interrupted.ombr.part', 'rb') as staged:
    prefix = staged.read()
try:
    save('/interrupted.ombr', 8)
except OSError as error:
    assert error.args[0] == errno.EEXIST
else:
    raise AssertionError('staging collision did not block the save')
with open('/interrupted.ombr.part', 'rb') as staged:
    assert staged.read() == prefix
os.remove('/interrupted.ombr.part')
size = save('/interrupted.ombr', 8)
assert 'interrupted.ombr.part' not in os.listdir('/')
print(json.dumps(size))
""")
            retried_size = json.loads(read_program(console, "retry after clearing interrupted staging",
                                                  timeout_s=_FAT_TIMEOUT_S))
            _require(48 + 8 * RECORD.size <= retried_size <= 48 + (8 + 32) * RECORD.size,
                     "retried snapshot size is outside the bound")

    volume = directory / "snapshot.fat"
    with (directory / "flash.bin").open("rb") as flash:
        flash.seek(_FAT_OFFSET)
        volume.write_bytes(flash.read())
    subprocess.run(["fsck.fat", "-n", volume], check=True, capture_output=True, timeout=15)
    output = directory / "capture.ombr"
    subprocess.run(["mcopy", "-i", volume, "::capture.ombr", output], check=True, timeout=15)
    retried = directory / "interrupted.ombr"
    subprocess.run(["mcopy", "-i", volume, "::interrupted.ombr", retried], check=True, timeout=15)
    _require(replay(retried.read_bytes())["records"] == 8, "retried archive does not replay")
    archive = output.read_bytes()
    _require(hashlib.sha256(archive).hexdigest() == digest, "host readback differs from guest snapshot")
    summary = replay(archive)
    _require(summary["records"] == 128 and summary["fault_records"] == 32 and summary["fault_mask"] & 8,
             "bounded archive lost recent frames or the fault tail")
    _require(summary["gap_slots_at_export"] >= report["replay"]["gap_slots_at_export"],
             "snapshot lost the cumulative gap count")
    report["snapshot"] = {
        "bytes": size, "sha256": digest, "records": summary["records"], "fault_records": summary["fault_records"],
        "gap_slots_at_export": summary["gap_slots_at_export"],
        "cold_boot_readback": True, "fat_consistent": True, "short_write_removed": True, "overwrite_refused": True,
        "interrupted_prefix_bytes": 64, "interrupted_snapshot_unpublished": True, "retry_replayed": True,
    }
    return archive


def _run(qemu, directory, report, *, allocation_failure, save_snapshot):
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
    pass
else:
    raise AssertionError('export accepted without recording storage')
try:
    rec.snapshot(1)
except RuntimeError as error:
    assert str(error) == 'recording is unavailable'
else:
    raise AssertionError('snapshot accepted without recording storage')
print(json.dumps([before, native_core.sonar()[2], rec.status()[3]]))
""", "failed allocator isolation")
                    _require(summary[1] > summary[0] and summary[2] == 0,
                             "allocation failure disturbed native acquisition")
                    report["allocator_failure_isolated"] = True
                    report["snapshot_unavailable_without_recording"] = True
                    return None, None
                archive = _record(console, silence, peer, initial, report)
                saved = _save_snapshot(console) if save_snapshot else None
                return archive, saved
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
    parser.add_argument("--snapshot-output", type=Path, help="verify a FAT snapshot and export the cold-boot readback")
    args = parser.parse_args()
    if args.snapshot_output and args.allocation_failure:
        parser.error("a FAT snapshot requires an enabled recorder")
    report = {"passed": False}
    try:
        qemu = shutil.which(args.qemu)
        if qemu is None or args.flash.stat().st_size != _FLASH_SIZE:
            raise ValueError("Espressif QEMU and an 8 MiB emulated flash file are required")
        base = args.flash.read_bytes()
        with TemporaryDirectory(prefix="mbot-record-") as work:
            directory = Path(work)
            (directory / "flash.bin").write_bytes(base)
            archive, saved = _run(qemu, directory, report, allocation_failure=args.allocation_failure,
                                  save_snapshot=args.snapshot_output is not None)
            snapshot = None
            if saved is not None:
                _interrupt_snapshot(qemu, directory)
                snapshot = _readback_snapshot(qemu, directory, saved, report)
        _require(args.flash.read_bytes() == base, "source flash image changed")
        if args.expect_gap:
            _require(archive is not None and report["replay"]["gap_slots_in_records"] > 0,
                     "the export contains no skipped scheduler slots")
        if archive is not None and args.output is not None:
            with args.output.open("xb") as file:
                file.write(archive)
        if snapshot is not None:
            with args.snapshot_output.open("xb") as file:
                file.write(snapshot)
        report["passed"] = True
    except (OSError, RuntimeError, ValueError, subprocess.SubprocessError) as error:
        report["error"] = str(error)
    print(json.dumps(report, indent=2))
    return 0 if report["passed"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
