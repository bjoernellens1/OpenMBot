"""Verify standard MicroPython programming and recovery on disposable QEMU flash."""

import argparse
import hashlib
from select import select
from time import sleep
import json
from pathlib import Path
import shutil
import subprocess
from tempfile import TemporaryDirectory

from openmbot import link
from scripts.probe_link_qemu import enter_maintenance
from scripts.qemu_maintenance_relay import maintenance_port
from scripts.qemu_console import boot_qemu, connect_uart, read_console
from scripts.qemu_mbuild_smoke import _FLASH_SIZE, _run, _stage_link, _start_link_probe


_PROGRAM = """import os

result = sum(range(10))
with open("/openmbot-witness.txt", "w") as file:
    file.write(str(result))
os.sync()
print("OPENMBOT-STANDALONE", result)
"""
_FAILURE = 'raise RuntimeError("openmbot-startup-fixture")\n'
_EMULATED_FAT_TIMEOUT_S = 45


def _remote(mpremote, port, *command, timeout_s=15):
    result = subprocess.run(
        [mpremote, "connect", str(port), "resume", *command],
        capture_output=True, text=True, errors="replace", timeout=timeout_s,
    )
    if result.returncode:
        detail = (result.stderr or result.stdout).strip()
        raise RuntimeError(f"mpremote {command[0]} failed: {detail}")


def _download(mpremote, port, filename, local):
    _remote(mpremote, port, "fs", "cp", f":/{filename}", str(local))
    return local.read_bytes()


def _upload_startup(mpremote, port, local):
    _remote(mpremote, port, "fs", "cp", str(local), ":/main.py", timeout_s=_EMULATED_FAT_TIMEOUT_S)
    _remote(mpremote, port, "exec", "import os; os.sync()", timeout_s=_EMULATED_FAT_TIMEOUT_S)


def _check_boot(directory, process, marker, stage):
    with connect_uart(directory / "console.sock", process) as console:
        output = read_console(console, b">>> ", stage)
    if marker not in output:
        raise RuntimeError(f"expected output missing during {stage}")


def run(qemu, mpremote, directory, report):
    uart = directory / "console.sock"
    saved_startup = directory / "link-startup.py"
    program = directory / "standalone.py"
    broken = directory / "broken-startup.py"
    download = directory / "read-back"
    program.write_text(_PROGRAM, encoding="utf-8")
    broken.write_text(_FAILURE, encoding="utf-8")

    _stage_link(directory)
    with boot_qemu(qemu, directory) as process:
        with connect_uart(uart, process) as console:
            probe = _start_link_probe(console, report)
            enter_maintenance(probe, report)
        with maintenance_port(uart, directory) as port:
            original = _download(mpremote, port, "main.py", saved_startup)
            if not original:
                raise RuntimeError("the original Link startup was empty")
            _upload_startup(mpremote, port, program)
            if _download(mpremote, port, "main.py", download) != program.read_bytes():
                raise RuntimeError("the uploaded standalone program differed on readback")
    report["program_uploaded_and_verified"] = True

    with boot_qemu(qemu, directory) as process:
        _check_boot(directory, process, b"OPENMBOT-STANDALONE 45", "standalone cold boot")
        with maintenance_port(uart, directory) as port:
            result = _download(mpremote, port, "openmbot-witness.txt", download)
            if result != b"45":
                raise RuntimeError("the standalone program did not persist its result")
            _upload_startup(mpremote, port, broken)
    report["standalone_program_result"] = int(result)

    with boot_qemu(qemu, directory) as process:
        _check_boot(directory, process, b"RuntimeError: openmbot-startup-fixture", "failed startup")
        with maintenance_port(uart, directory) as port:
            if _download(mpremote, port, "openmbot-witness.txt", download) != result:
                raise RuntimeError("the startup failure lost the user program result")
            _upload_startup(mpremote, port, saved_startup)
            if _download(mpremote, port, "main.py", download) != original:
                raise RuntimeError("Link startup restoration did not match the saved bytes")
    report["startup_failure_recovered"] = True
    report["user_result_preserved"] = True

    recovery = {"exchanges": []}
    _run(qemu, directory, recovery, link_mode=True, sdk_mode=False, telemetry_samples=None)
    report["restored_link_exchanges"] = len(recovery["exchanges"])
    report["restored_maintenance_ctrl_c"] = recovery["maintenance_ctrl_c_restored"]


_NATIVE_WORKLOAD = """import __main__
import gc
import time

start = time.ticks_ms()
try:
    while True:
        data = [bytearray(512) for _ in range(40)]
        gc.collect()
finally:
    __main__.workload_window = start, time.ticks_ms()
"""
_REPAIRED_STARTUP = "startup_repaired = True\n"


def run_native(qemu, mpremote, directory, report, *, mpy_cross=None):
    uart = directory / "console.sock"
    workload = directory / "native_link_workload.py"
    repaired = directory / "repaired-startup.py"
    download = directory / "read-back"
    workload.write_text(_NATIVE_WORKLOAD, encoding="utf-8")
    repaired.write_text(_REPAIRED_STARTUP, encoding="utf-8")
    program = workload
    compiled = None
    if mpy_cross is not None:
        compiled = workload.with_suffix(".mpy")
        subprocess.run([mpy_cross, "-s", workload.name, "-o", str(compiled), str(workload)],
                       check=True, capture_output=True, timeout=15)
        program = directory / "startup.py"
        program.write_text(f"import {workload.stem}\n", encoding="utf-8")
    with boot_qemu(qemu, directory) as process:
        with connect_uart(uart, process) as console:
            probe = _start_link_probe(console, report)
            retired_session = probe.session
            retired_sequence = probe.sequence
            enter_maintenance(probe, report)

        with maintenance_port(uart, directory) as port:
            if compiled is not None:
                _remote(mpremote, port, "fs", "cp", str(compiled), f":/{compiled.name}",
                        timeout_s=_EMULATED_FAT_TIMEOUT_S)
                saved = _download(mpremote, port, compiled.name, download)
                if saved != compiled.read_bytes():
                    raise RuntimeError("mpremote upload changed the compiled workload")
                report["uploaded_mpy_sha256"] = hashlib.sha256(saved).hexdigest()
            _upload_startup(mpremote, port, program)
            if _download(mpremote, port, "main.py", download) != program.read_bytes():
                raise RuntimeError("mpremote upload changed the startup program")
            _remote(mpremote, port, "reset")

        with connect_uart(uart, process) as console:
            probe = _start_link_probe(console, report)
            if retired_session == probe.session:
                raise RuntimeError("native Link reused the previous session after maintenance")
            stale = link.encode(link.PING, retired_session, retired_sequence + 2, b"retired")
            console.sendall(stale)
            if probe.pending or select((console,), (), (), 0.1)[0]:
                raise RuntimeError("native Link answered a retired pre-maintenance session")
            interrupted_session = probe.session
            ticks = []
            for index in range(10):
                probe.ping(index.to_bytes(1, "little"))
                ticks.append(probe.status()["ticks_ms"])
                sleep(0.25)
            enter_maintenance(probe, report, interrupt_startup=True)

        with maintenance_port(uart, directory) as port:
            _remote(mpremote, port, "exec", """with open("/link-workload.txt", "w") as file:
    file.write("%d %d" % workload_window)
""", timeout_s=_EMULATED_FAT_TIMEOUT_S)
            result = _download(mpremote, port, "link-workload.txt", download)
            start, end = map(int, result.split())
            replies_during_workload = [tick for tick in ticks if start <= tick <= end]
            if not replies_during_workload:
                raise RuntimeError("native Link did not answer while the uploaded program ran")
            _upload_startup(mpremote, port, repaired)
            _remote(mpremote, port, "reset")

        with connect_uart(uart, process) as console:
            probe = _start_link_probe(console, report)
            if probe.session in (retired_session, interrupted_session):
                raise RuntimeError("native Link reused a session after repairing the startup")
            probe.ping(b"startup repaired")
            enter_maintenance(probe, report)

        with maintenance_port(uart, directory) as port:
            _remote(mpremote, port, "exec", "assert startup_repaired")
            if _download(mpremote, port, "link-workload.txt", download) != result:
                raise RuntimeError("the interrupted startup's result was lost after repair")

    report.update(program_uploaded_and_verified=True, return_via_hard_reset=True,
                  fresh_session=True, stale_session_quiet=True, workload_window_ms=[start, end],
                  responses_during_compute_and_gc=len(replies_during_workload),
                  repaired_startup_verified=True, user_result_preserved=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--qemu", required=True, help="Espressif qemu-system-xtensa executable")
    parser.add_argument("--flash", required=True, type=Path, help="prepared public 8 MiB emulated flash image")
    parser.add_argument("--mpremote", default="mpremote", help="upstream mpremote executable")
    parser.add_argument("--native-core", action="store_true",
                        help="exercise native Link handover and resume through hard reset")
    parser.add_argument("--mpy-cross", help="compile the native workload as portable MicroPython bytecode")
    args = parser.parse_args()
    if args.mpy_cross and not args.native_core:
        parser.error("--mpy-cross requires --native-core")
    report = {"passed": False}
    try:
        qemu, mpremote = shutil.which(args.qemu), shutil.which(args.mpremote)
        if qemu is None or mpremote is None:
            raise ValueError("Espressif QEMU and upstream mpremote executables are required")
        if not args.flash.is_file() or args.flash.stat().st_size != _FLASH_SIZE:
            raise ValueError("--flash must be an 8 MiB regular emulated flash file")
        base = args.flash.read_bytes()
        report["qemu_version"] = subprocess.check_output(
            [qemu, "--version"], text=True, timeout=5,
        ).splitlines()[0]
        report["mpremote_version"] = subprocess.check_output(
            [mpremote, "--version"], text=True, timeout=5,
        ).strip()
        mpy_cross = None
        if args.mpy_cross:
            mpy_cross = shutil.which(args.mpy_cross)
            if mpy_cross is None:
                raise ValueError("a runnable mpy-cross is required")
            mpy_cross = str(Path(mpy_cross).resolve())
            report["mpy_cross_version"] = subprocess.check_output(
                [mpy_cross, "--version"], text=True, timeout=5,
            ).strip()
        with TemporaryDirectory(prefix="mbot-maintenance-") as scratch:
            directory = Path(scratch)
            (directory / "flash.bin").write_bytes(base)
            qemu, mpremote = str(Path(qemu).resolve()), str(Path(mpremote).resolve())
            if args.native_core:
                run_native(qemu, mpremote, directory, report, mpy_cross=mpy_cross)
            else:
                run(qemu, mpremote, directory, report)
        report["source_image_unchanged"] = args.flash.read_bytes() == base
        if not report["source_image_unchanged"]:
            raise RuntimeError("the input flash image changed during the witness")
        report["passed"] = True
    except (OSError, RuntimeError, ValueError, subprocess.SubprocessError) as error:
        report["error"] = str(error)
    print(json.dumps(report, indent=2))
    return 0 if report["passed"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
