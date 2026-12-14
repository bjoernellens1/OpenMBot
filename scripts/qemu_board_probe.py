"""Boot the standalone C8 board-services witness from an ESP-IDF build."""

import argparse
import json
from pathlib import Path
import re
import shutil
import subprocess
from tempfile import TemporaryDirectory
from time import monotonic, sleep


_FLASH_SIZE = 8 * 1024 * 1024
_MARKERS = ("BOARD_AUDIO", "BOARD_LCD", "BOARD_HIMEM", "BOARD_ULP", "BOARD_DONE")


def _assemble(build):
    settings = json.loads((build / "flasher_args.json").read_bytes())
    image = bytearray(b"\xff" * _FLASH_SIZE)
    last_end = 0
    files = sorted((int(key, 0), name) for key, name in settings["flash_files"].items())
    for offset, name in files:
        contents = (build / name).read_bytes()
        end = offset + len(contents)
        if not contents or offset < last_end or end > _FLASH_SIZE:
            raise ValueError("ESP-IDF flash regions overlap or exceed the disposable image")
        image[offset:end] = contents
        last_end = end
    return image


def _run(qemu, directory, psram_mib):
    log = directory / "uart.log"
    command = [
        qemu, "-nographic", "-machine", "esp32", "-m", f"{psram_mib}M", "-nic", "none",
        "-monitor", "none", "-serial", f"file:{log.name}",
        "-drive", "file=flash.bin,if=mtd,format=raw",
    ]
    with (directory / "qemu.log").open("wb") as errors, subprocess.Popen(
        command, cwd=directory, stdin=subprocess.DEVNULL, stdout=errors, stderr=errors,
    ) as process:
        deadline = monotonic() + 15
        try:
            while process.poll() is None and monotonic() < deadline:
                data = log.read_text(errors="replace") if log.exists() else ""
                if re.search(r"^BOARD_DONE failures=\d+\r?\n", data, re.M):
                    break
                sleep(0.10)
        finally:
            if process.poll() is None:
                process.terminate()
                try:
                    process.wait(timeout=2)
                except subprocess.TimeoutExpired:
                    process.kill()
                    process.wait(timeout=2)
    output = log.read_text(errors="replace") if log.exists() else ""
    result = {}
    for line in output.splitlines():
        name, _, fields = line.partition(" ")
        if name in _MARKERS:
            result[name] = {key: int(value) for key, value in (pair.split("=") for pair in fields.split())}
    if result.keys() != set(_MARKERS):
        raise RuntimeError(f"board witness did not finish: {output[-400:]}")
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--qemu", required=True)
    parser.add_argument("--build", type=Path, required=True)
    parser.add_argument("--psram-mib", choices=(4, 8), default=4, type=int)
    args = parser.parse_args()
    report = {"passed": False, "requested_psram_mib": args.psram_mib}
    try:
        qemu = shutil.which(args.qemu)
        if qemu is None:
            raise ValueError("Espressif QEMU is required")
        with TemporaryDirectory(prefix="mbot-board-") as work:
            directory = Path(work)
            (directory / "flash.bin").write_bytes(_assemble(args.build))
            report["witness"] = _run(str(Path(qemu).resolve()), directory, args.psram_mib)
        if report["witness"]["BOARD_DONE"]["failures"]:
            raise RuntimeError("C8 board witness reported a failure")
        report["passed"] = True
    except (OSError, RuntimeError, ValueError, subprocess.SubprocessError) as error:
        report["error"] = str(error)
    print(json.dumps(report, indent=2))
    return 0 if report["passed"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
