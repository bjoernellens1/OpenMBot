"""Verify the Connected image's frozen peer code and MAC without starting Wi-Fi."""

import argparse
from concurrent.futures import ThreadPoolExecutor
import hashlib
import hmac
import json
from pathlib import Path
from select import select
import shutil
from tempfile import TemporaryDirectory
from threading import Event

from openmbot.sim import Robot, Room
from openmbot.virtual_mbuild import Mbot2Peer
from scripts.probe_link_qemu import enter_maintenance
from scripts.qemu_console import boot_qemu, connect_uart, read_console, send_program
from scripts.qemu_core_probe import _enter_raw
from scripts.qemu_mbuild_smoke import _FLASH_SIZE, _read_mbuild_query, _start_link_probe


_WITNESS = """import json, binascii, espnow, tls, native_core, struct
from connected import Peer, STATE, STATE_FIELDS
from connected_board import CHANNEL
from time import sleep_ms
a = Peer(lambda: 0x100000001)
b = Peer(lambda: 0x200000001)
probe = a.probe(10000)
reply, _, _ = b.receive(probe, 12300)
_, _, decision = a.receive(reply, 10800)

def check_sample_age(rate):
    def remote(t):
        return 1000000 + t * rate // 1000000
    receiver = Peer(lambda: 0x300000001)
    sender = Peer(lambda: 0x400000001)
    proof, _, _ = receiver.receive(sender.probe(remote(10000)), 10000)
    assert sender.receive(proof, remote(10000))[2] == "synchronized"
    payload = struct.pack(STATE_FIELDS, 1, 1, 1, 1, 480, -5, 5, 1500, 0, 0, 0, 0, 0x55)
    stale = sender.outgoing(STATE, remote(750000), payload)
    fresh = sender.outgoing(STATE, remote(750220), payload)
    proof, _, _ = sender.receive(receiver.probe(1000000), remote(1000000))
    assert receiver.receive(proof, 1000000)[2] == "synchronized"
    _, _, stale_decision = receiver.receive(stale, 1000020)
    _, sample, fresh_decision = receiver.receive(fresh, 1000020)
    return [rate, stale_decision, fresh_decision, sample[-1] if sample else None]

key = bytes(range(16))
body = b"Connected QEMU witness"
tag = native_core.radio_mac(key, body)[:16]
snapshot = None
for _ in range(10):
    snapshot = native_core.radio_state()
    if snapshot[1][3] and snapshot[2][3] == 1500:
        break
    sleep_ms(100)
report = {
    "channel": CHANNEL,
    "radio_active": espnow.ESPNow().active(),
    "tls_client_available": hasattr(tls, "PROTOCOL_TLS_CLIENT"),
    "clock_decision": decision, "clock_offset_us": a.offset_bounds(11000),
    "sample_age_before_latest_probe": [check_sample_age(rate) for rate in (999800, 1000200)],
    "valid_tag": native_core.radio_verify(key, body + tag),
    "altered_tag": native_core.radio_verify(key, body + tag[:-1] + bytes([tag[-1] ^ 1])),
    "tag_hex": binascii.hexlify(tag).decode(),
    "sonar_mm": snapshot[2][3], "sonar_valid": (snapshot[4] >> 6) & 3,
}
"""


def _run(qemu, directory, report, ca_der):
    stop = Event()
    with (
        boot_qemu(qemu, directory, uart2=True) as process,
        connect_uart(directory / "console.sock", process) as console,
        connect_uart(directory / "mbuild.sock", process) as bus,
    ):
        def serve():
            peer = Mbot2Peer(Robot(room=Room(max_x_m=1.5)))
            while not stop.is_set():
                if select((bus,), (), (), 0.1)[0]:
                    reply = peer.feed(_read_mbuild_query(bus))
                    if not reply:
                        raise RuntimeError("unrecognized UART2 query")
                    bus.sendall(reply)

        with ThreadPoolExecutor(max_workers=1) as pool:
            worker = pool.submit(serve)
            try:
                probe = _start_link_probe(console, report)
                probe.ping(b"Connected image")
                enter_maintenance(probe, report)
                _enter_raw(console)
                program = _WITNESS
                if ca_der:
                    program += ("from connected_board import _client_context\n"
                                f"context, _ = _client_context({ca_der!r})\n"
                                'report["tls_trust_loaded"] = context.verify_mode == tls.CERT_REQUIRED\n')
                send_program(console, program + "print(json.dumps(report))\n")
                response = read_console(console, b"\x04>", "Connected radio-off firmware witness")
                if not (response.startswith(b"OK") and response.endswith(b"\x04\x04>")):
                    error = response.split(b"\x04")[-2].decode("utf-8", errors="replace").strip()
                    raise RuntimeError(error)
                result = json.loads(response[2:-3])
            finally:
                stop.set()
                worker.result(timeout=3)
    expected = hmac.new(bytes(range(16)), b"Connected QEMU witness", hashlib.sha256).hexdigest()[:32]
    age_results = result["sample_age_before_latest_probe"]
    if (result["radio_active"] or result["channel"] != 6 or not result["tls_client_available"]
            or result["clock_decision"] != "synchronized"
            or not result["clock_offset_us"][0] <= 2000 <= result["clock_offset_us"][1]
            or [row[0] for row in age_results] != [999800, 1000200]
            or any(stale != "stale" or fresh != "accepted" or not bounds[0] <= 249800 <= bounds[1] <= 250000
                   for _, stale, fresh, bounds in age_results)
            or not result["valid_tag"] or result["altered_tag"] or result["tag_hex"] != expected
            or (ca_der and not result["tls_trust_loaded"])
            or (result["sonar_mm"], result["sonar_valid"]) != (1500, 1)):
        raise RuntimeError(f"Connected firmware witness failed: {result}")
    report["firmware_checks"] = result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--qemu", required=True)
    parser.add_argument("--flash", required=True, type=Path)
    parser.add_argument("--ca-der", type=Path, help="optionally verify a test CA can be loaded by board TLS")
    args = parser.parse_args()
    report = {"passed": False}
    try:
        qemu = shutil.which(args.qemu)
        if qemu is None or args.flash.stat().st_size != _FLASH_SIZE:
            raise ValueError("Espressif QEMU and an 8 MiB emulated flash file are required")
        base = args.flash.read_bytes()
        ca_der = None if args.ca_der is None else args.ca_der.read_bytes()
        if ca_der is not None and not 0 < len(ca_der) <= 8192:
            raise ValueError("expected a nonempty DER certificate of at most 8 KiB")
        with TemporaryDirectory(prefix="mbot-connected-") as work:
            directory = Path(work)
            (directory / "flash.bin").write_bytes(base)
            _run(qemu, directory, report, ca_der)
        if args.flash.read_bytes() != base:
            raise RuntimeError("source flash image changed")
        report["passed"] = True
    except (OSError, RuntimeError, ValueError) as error:
        report["error"] = str(error)
    print(json.dumps(report, indent=2))
    return 0 if report["passed"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
