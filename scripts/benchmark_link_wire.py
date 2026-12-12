"""Compare Link COBS and a bounded JSON reference on disposable QEMU boots."""

import argparse
from contextlib import nullcontext
import json
from pathlib import Path
import shutil
import subprocess
from tempfile import TemporaryDirectory
from time import perf_counter_ns
from unittest.mock import patch

from openmbot import link
from scripts import link_json_reference
from scripts.probe_link_qemu import Probe, connect


_ROOT = Path(__file__).resolve().parents[1]
_FAT_OFFSET = 0x610000
_WORKLOADS = {"ping_4_bytes": 4, "ping_32_bytes": 32, "status": 0}
_JSON_STARTUP = """import link
import link_json_reference
link.encode = link_json_reference.encode
link.Decoder = link_json_reference.Decoder
"""


class CountedWire:
    def __init__(self, socket):
        self.socket = socket
        self.sent = self.received = 0

    def settimeout(self, seconds):
        self.socket.settimeout(seconds)

    def sendall(self, data):
        self.socket.sendall(data)
        self.sent += len(data)

    def recv(self, size):
        data = self.socket.recv(size)
        self.received += len(data)
        return data


def run_traffic(wire, count, framing):
    probe = Probe(wire)
    probe.wait_for(link.STARTUP_DELIMITERS)
    version = probe.hello()
    before = probe.status()["gc_free_bytes"]
    # Check that a corrupt frame and a replay produce no competing reply.
    corrupt = bytearray(link.encode(link.PING, probe.session, probe.sequence + 1, b"crc"))
    corrupt[-2 if framing == "cobs" else -3] ^= 1
    wire.sendall(corrupt)
    wire.sendall(link.encode(link.PING, probe.session, probe.sequence, b"replay"))
    probe.ping(b"ready")
    samples = {}
    for name, size in _WORKLOADS.items():
        wire.sent = wire.received = 0
        elapsed = []
        for index in range(count):
            payload = bytes((index + offset) % 256 for offset in range(size))
            start = perf_counter_ns()
            if size:
                probe.ping(payload)
            else:
                probe.status()
            elapsed.append((perf_counter_ns() - start) / 1e6)
        elapsed.sort()
        samples[name] = {
            "count": count,
            "request_bytes": wire.sent,
            "reply_bytes": wire.received,
            "wall_rtt_ms": {
                f"p{p}": elapsed[(p * count + 99) // 100 - 1] for p in (50, 95, 99)
            },
        }
    after = probe.status()["gc_free_bytes"]
    return {"framing": framing, "micropython_version": version, "workloads": samples,
            "gc_free_bytes_before": before, "gc_free_bytes_after": after}


def prepare_flash(source, directory, framing):
    target = directory / "flash.bin"
    shutil.copyfile(source, target)
    app = (_ROOT / "firmware/usb_link/main.py").read_text(encoding="utf-8")
    files = [(_ROOT / "openmbot/link.py", "link.py")]
    if framing == "json":
        app = _JSON_STARTUP + app
        files.append((_ROOT / "scripts/link_json_reference.py", "link_json_reference.py"))
    entry_point = directory / "main.py"
    entry_point.write_text(app, encoding="utf-8")
    files.append((entry_point, "main.py"))
    for path, dest in files:
        subprocess.run(["mcopy", "-o", "-i", f"{target}@@{_FAT_OFFSET}", path, f"::{dest}"],
                       check=True, timeout=10)


def trial(qemu, flash, framing, count):
    config = (patch.multiple(link, encode=link_json_reference.encode, Decoder=link_json_reference.Decoder)
              if framing == "json" else nullcontext())
    with TemporaryDirectory(prefix="mbot-wire-") as scratch, config:
        directory = Path(scratch)
        prepare_flash(flash, directory, framing)
        command = [
            qemu, "-nographic", "-machine", "esp32", "-m", "4M", "-monitor", "none",
            "-serial", "unix:uart.sock,server=on,wait=on", "-serial", "null",
            "-drive", "file=flash.bin,if=mtd,format=raw",
        ]
        with subprocess.Popen(command, cwd=directory, stdin=subprocess.DEVNULL,
                              stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL) as process:
            try:
                with connect(str(directory / "uart.sock")) as socket:
                    return run_traffic(CountedWire(socket), count, framing)
            finally:
                if process.poll() is None:
                    process.terminate()
                    try:
                        process.wait(timeout=2)
                    except subprocess.TimeoutExpired:
                        process.kill()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--qemu", required=True, help="Espressif qemu-system-xtensa executable")
    parser.add_argument("--flash", required=True, type=Path, help="prepared 8 MiB emulated CONTROL flash")
    parser.add_argument("--pairs", type=int, default=3, help="number of fresh-boot pairs")
    parser.add_argument("--samples", type=int, default=256, help="timed exchanges per workload and boot")
    args = parser.parse_args()
    qemu = shutil.which(args.qemu)
    if qemu is None:
        parser.error("Espressif QEMU executable was not found")
    if not args.flash.is_file() or args.flash.stat().st_size != 8 * 1024 * 1024:
        parser.error("--flash must point to a prepared 8 MiB file")
    if args.pairs < 1 or not 1 <= args.samples <= 10000:
        parser.error("use positive --pairs and between 1 and 10000 --samples")
    qemu = str(Path(qemu).resolve())
    if shutil.which("mcopy") is None:
        parser.error("mcopy is required to prepare the disposable FAT volumes")
    version = subprocess.check_output([qemu, "--version"], text=True, timeout=10).splitlines()[0]
    trials = []
    for index in range(args.pairs):
        order = ("cobs", "json") if index % 2 == 0 else ("json", "cobs")
        for framing in order:
            trials.append(trial(qemu, args.flash, framing, args.samples))
    print(json.dumps({"qemu_version": version, "trials": trials}, indent=2))


if __name__ == "__main__":
    main()
