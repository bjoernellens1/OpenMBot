"""Verify standard MicroPython programming and recovery on disposable QEMU flash."""

import argparse
import json
from pathlib import Path
import shutil
import subprocess
from tempfile import TemporaryDirectory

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


def _remote(mpremote, port, *command):
    result = subprocess.run(
        [mpremote, "connect", str(port), "resume", *command],
        capture_output=True, text=True, errors="replace", timeout=15,
    )
    if result.returncode:
        detail = (result.stderr or result.stdout).strip()
        raise RuntimeError(f"mpremote {command[0]} failed: {detail}")


def _download(mpremote, port, filename, local):
    _remote(mpremote, port, "fs", "cp", f":/{filename}", str(local))
    return local.read_bytes()


def _upload_startup(mpremote, port, local):
    _remote(mpremote, port, "fs", "cp", str(local), ":/main.py")
    _remote(mpremote, port, "exec", "import os; os.sync()")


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


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--qemu", required=True, help="Espressif qemu-system-xtensa executable")
    parser.add_argument("--flash", required=True, type=Path, help="prepared public 8 MiB emulated flash image")
    parser.add_argument("--mpremote", default="mpremote", help="upstream mpremote executable")
    args = parser.parse_args()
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
        with TemporaryDirectory(prefix="mbot-maintenance-") as scratch:
            directory = Path(scratch)
            (directory / "flash.bin").write_bytes(base)
            run(str(Path(qemu).resolve()), str(Path(mpremote).resolve()), directory, report)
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
