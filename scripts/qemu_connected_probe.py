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
from scripts.qemu_core_probe import _enter_raw, _raw
from scripts.qemu_mbuild_smoke import _FLASH_SIZE, _RANGE_REQUEST, _read_mbuild_query, _start_link_probe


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


_PAIRED_WITNESS = r"""from connected import EVENT
from connected_board import Connected
from network import WLAN
addresses = (b"\x02left0", b"\x02right")
pmk, lmk = bytes(range(1, 17)), bytes(range(17, 33))

class Station:
    def active(self):
        return True
    def config(self, name):
        assert name == "channel"
        return CHANNEL

class Radio:
    def __init__(self, address):
        self.address, self.enabled, self.incoming = address, False, []
        self.deliver = True
        self.tx = self.rx = 0
        self.last_state = None

    def active(self, enabled=None):
        if enabled is not None:
            self.enabled = enabled
        return self.enabled

    def set_pmk(self, key):
        assert key == pmk

    def add_peer(self, address, **settings):
        assert address in addresses and address != self.address
        assert settings == {"lmk": lmk, "channel": CHANNEL, "ifidx": WLAN.IF_STA, "encrypt": True}
        self.peer = address

    def peer_count(self):
        return 1, 1

    def send(self, peer, packet, blocking):
        assert self.enabled and peer == self.peer and not blocking and len(packet) < 250
        self.tx += 1
        if self.deliver:
            radios[peer].incoming.append((self.address, packet))
        if packet[1] == STATE:
            self.last_state = packet
        return True

    def irecv(self, timeout):
        assert self.enabled and timeout == 0
        if not self.incoming:
            return None, None
        self.rx += 1
        source, packet = self.incoming.pop(0)
        return bytearray(source), bytearray(packet)

    def stats(self):
        return self.tx, self.tx, 0, self.rx, 0

radios = {address: Radio(address) for address in addresses}
real_espnow = espnow.ESPNow
try:
    espnow.ESPNow = lambda: radios[addresses[0]]
    left = Connected(Station(), addresses[1], pmk, lmk, rate=50)
    espnow.ESPNow = lambda: radios[addresses[1]]
    right = Connected(Station(), addresses[0], pmk, lmk, rate=50)
finally:
    espnow.ESPNow = real_espnow

updates = {}
def observe(update):
    updates[update[0]] = update[3]

def wait_sonar(status, previous=None, millimetres=1500, reverse_after=0):
    end = native_core.monotonic_us() + 1500000
    while native_core.monotonic_us() < end:
        left.step()
        right.step(observe)
        state = updates.get(STATE)
        event = updates.get(EVENT)
        edge = [flags >> 6 for flags in event] if event else None
        if (state and state[7] == millimetres and state[-1] == ((status << 6) | 0x15)
                and left.health()["accepted_packets"]["state"] > reverse_after
                and (previous is None or edge == [previous, status])):
            return {"sonar_mm": state[7], "sonar_sequence": state[3], "validity_mask": state[-1],
                    "sonar_edge": edge if previous is not None else None}
        sleep_ms(2)
    raise RuntimeError("paired sonar state or transition did not arrive")

initial = wait_sonar(1)
peer = radios[addresses[1]]
packet = radios[addresses[0]].last_state
before = right.health()
peer.incoming.extend(((addresses[0], packet[:-1] + bytes([packet[-1] ^ 1])),
                      (addresses[0], packet), (b"\x02other", packet)))
right.step(observe)
after = right.health()
print(json.dumps({
    "initial": initial, "clock_offset_us": before["clock_offset_us"],
    "reverse_states": left.health()["accepted_packets"]["state"],
    "rejected_tags": after["rejected_tags"] - before["rejected_tags"],
    "foreign_packets": after["foreign_packets"] - before["foreign_packets"],
    "replays": after["receive_decisions"].get("repeated_or_reordered", 0)
        - before["receive_decisions"].get("repeated_or_reordered", 0),
    "challenge_changed_state": before["accepted_packets"] != after["accepted_packets"],
}))
"""


_PAIRED_RECONNECT = """nodes = (left, right)
retired = radios[addresses[0]].last_state
before = [node.health() for node in nodes]
for radio in radios.values():
    radio.deliver = False
    radio.incoming.clear()

deadline = native_core.monotonic_us() + 3000000
while native_core.monotonic_us() < deadline:
    left.step()
    right.step()
    offline = [node.health() for node in nodes]
    expired = [after["expired_clock_proofs"] - prior["expired_clock_proofs"]
               for prior, after in zip(before, offline)]
    if expired == [1, 1]:
        break
    sleep_ms(5)
else:
    raise RuntimeError("both Connected peers did not expire their clock proofs")

for radio in radios.values():
    radio.deliver = True
updates.clear()
reading = wait_sonar(1, millimetres=900, reverse_after=offline[0]["accepted_packets"]["state"])
online = [node.health() for node in nodes]

peer = radios[addresses[1]]
peer.incoming.clear()
peer.incoming.append((addresses[0], retired))
right.step(observe)
challenged = right.health()
print(json.dumps({
    "proofs_before": [health["clock_offset_us"] for health in before],
    "proofs_offline": [health["clock_offset_us"] for health in offline],
    "proofs_after": [health["clock_offset_us"] for health in online],
    "expired_proofs": expired,
    "offline_telemetry_unchanged": all(old["accepted_packets"] == new["accepted_packets"]
                                      for old, new in zip(before, offline)),
    "new_states": [new["accepted_packets"]["state"] - old["accepted_packets"]["state"]
                   for old, new in zip(offline, online)],
    "sonar": reading,
    "retired_session_rejections": challenged["receive_decisions"].get("session", 0)
        - online[1]["receive_decisions"].get("session", 0),
    "retired_packet_changed_state": online[1]["accepted_packets"] != challenged["accepted_packets"],
}))
"""


def _paired_sonar(console, sonar_silent, sonar_near):
    report = _raw(console, _PAIRED_WITNESS, "paired Connected state and authentication")
    sonar_silent.set()
    report["silence"] = _raw(console, "print(json.dumps(wait_sonar(2, 1)))", "paired sonar silence")
    sonar_near.set()
    sonar_silent.clear()
    report["recovered"] = _raw(console, "print(json.dumps(wait_sonar(1, 2, 900)))", "paired sonar recovery")
    reconnect = report["reconnect"] = _raw(console, _PAIRED_RECONNECT, "paired Connected transport recovery")
    report["radio_closed"] = _raw(console, """left.close()
right.close()
print(json.dumps(not (radios[addresses[0]].active() or radios[addresses[1]].active() or real_espnow().active())))
""", "paired radio cleanup")

    readings = [report[case] for case in ("initial", "silence", "recovered")]
    values = [(r["sonar_mm"], r["validity_mask"], r["sonar_edge"]) for r in readings]
    initial, silent, recovered = (r["sonar_sequence"] for r in readings)
    if (values != [(1500, 0x55, None), (1500, 0x95, [1, 2]), (900, 0x55, [2, 1])]
            or not 0 < initial <= silent < recovered
            or not report["clock_offset_us"][0] <= 0 <= report["clock_offset_us"][1]
            or not report["reverse_states"] or report["challenge_changed_state"] or not report["radio_closed"]
            or any(report[key] != 1 for key in ("rejected_tags", "foreign_packets", "replays"))):
        raise RuntimeError(f"paired Connected firmware witness failed: {report}")
    if (reconnect["proofs_offline"] != [None, None] or reconnect["expired_proofs"] != [1, 1]
            or not all(bounds and bounds[0] <= 0 <= bounds[1]
                       for bounds in reconnect["proofs_before"] + reconnect["proofs_after"])
            or not reconnect["offline_telemetry_unchanged"] or min(reconnect["new_states"]) <= 0
            or reconnect["sonar"]["sonar_sequence"] <= recovered
            or reconnect["retired_session_rejections"] != 1 or reconnect["retired_packet_changed_state"]):
        raise RuntimeError(f"paired Connected transport recovery failed: {reconnect}")
    return report


def _run(qemu, directory, report, ca_der):
    stop = Event()
    sonar_silent = Event()
    sonar_near = Event()
    with (
        boot_qemu(qemu, directory, uart2=True) as process,
        connect_uart(directory / "console.sock", process) as console,
        connect_uart(directory / "mbuild.sock", process) as bus,
    ):
        def serve():
            peer = Mbot2Peer(Robot(room=Room(max_x_m=1.5)))
            near_peer = Mbot2Peer(Robot(room=Room(max_x_m=0.9)))
            while not stop.is_set():
                if select((bus,), (), (), 0.1)[0]:
                    request = _read_mbuild_query(bus)
                    responder = peer
                    if request == _RANGE_REQUEST:
                        if sonar_silent.is_set():
                            continue
                        if sonar_near.is_set():
                            responder = near_peer
                    reply = responder.feed(request)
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
                report["paired_sonar"] = _paired_sonar(console, sonar_silent, sonar_near)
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
            _run(str(Path(qemu).resolve()), directory, report, ca_der)
        if args.flash.read_bytes() != base:
            raise RuntimeError("source flash image changed")
        report["passed"] = True
    except (OSError, RuntimeError, ValueError) as error:
        report["error"] = str(error)
    print(json.dumps(report, indent=2))
    return 0 if report["passed"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
