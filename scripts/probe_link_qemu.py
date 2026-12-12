"""Exercise the boot-time OpenMBot Link app on a disposable QEMU UART0 socket."""

import argparse
from contextlib import ExitStack, contextmanager
import json
from math import radians
import secrets
import socket
import struct
from time import monotonic, perf_counter_ns, sleep

from openmbot import link


_TIMEOUT_S = 10
_ENCODER_STATE = struct.Struct("<IBii")
_RANGE_STATE = struct.Struct("<IBH")


class Probe:
    def __init__(self, wire):
        self.wire = wire
        self.pending = bytearray()
        self.decoder = link.Decoder()
        self.session = link.NO_SESSION
        self.sequence = 0
        self.discarded_before_hello = 0
        self.capabilities = 0

    def _read(self, deadline):
        remaining = deadline - monotonic()
        if remaining <= 0:
            raise TimeoutError("UART0 response deadline expired")
        self.wire.settimeout(remaining)
        data = self.wire.recv(256)
        if not data:
            raise ConnectionError("QEMU closed UART0")
        return data

    def wait_for(self, marker):
        deadline = monotonic() + _TIMEOUT_S
        output = bytearray(self.pending)
        self.pending.clear()
        while marker not in output:
            output.extend(self._read(deadline))
        end = output.index(marker) + len(marker)
        self.pending.extend(output[end:])
        return bytes(output[:end])

    def _receive_frame(self, deadline):
        while True:
            for index, value in enumerate(self.pending):
                frame = self.decoder.push(value)
                if frame is not None:
                    del self.pending[:index + 1]
                    return frame
            self.pending[:] = self._read(deadline)

    def _exchange(self, operation, session, sequence, payload=b"", *, resync=False):
        self.wire.sendall(link.encode(operation, session, sequence, payload))
        deadline = monotonic() + _TIMEOUT_S
        while True:
            reply, token, correlated, value = self._receive_frame(deadline)
            if (reply, correlated) == (operation | link.REPLY, sequence):
                break
            if not resync:
                raise ValueError("unexpected reply operation or sequence")
            self.discarded_before_hello += 1
        if operation != link.HELLO and token != session:
            raise ValueError("unexpected reply session")
        return token, value

    def hello(self, *, resync=False):
        token, version = self._exchange(link.HELLO, link.NO_SESSION, secrets.randbits(32), resync=resync)
        if token in (link.NO_SESSION, self.session) or len(version) not in (3, 4):
            raise ValueError("invalid HELLO session or version")
        self.session, self.sequence = token, 0
        self.capabilities = version[3] if len(version) == 4 else 0
        return ".".join(map(str, version[:3]))

    def request(self, operation, payload=b""):
        self.sequence += 1
        _, value = self._exchange(operation, self.session, self.sequence, payload)
        return value

    def status(self):
        ticks, heap = struct.unpack("<II", self.request(link.STATUS))
        return {"ticks_ms": ticks, "gc_free_bytes": heap}

    def battery_state(self):
        ticks, valid, percent = struct.unpack("<IBB", self.request(link.READ_STATE))
        if valid not in (0, 1) or percent > 100 or (not valid and percent):
            raise ValueError("invalid battery state payload")
        return {"ticks_ms": ticks, "battery_percent": percent if valid else None}

    def encoder_state(self):
        value = self.request(link.READ_STATE, bytes((link.ENCODER_STATE,)))
        if len(value) != _ENCODER_STATE.size:
            raise ValueError("invalid encoder state length")
        ticks, valid, left, right = _ENCODER_STATE.unpack(value)
        if valid & ~3 or (left and not (valid & 1)) or (right and not (valid & 2)):
            raise ValueError("invalid encoder state payload")
        return {
            "ticks_ms": ticks,
            "left_encoder_rad": radians(left) if valid & 1 else None,
            "right_encoder_rad": radians(right) if valid & 2 else None,
        }

    def range_state(self):
        value = self.request(link.READ_STATE, bytes((link.RANGE_STATE,)))
        if len(value) != _RANGE_STATE.size:
            raise ValueError("invalid range state length")
        ticks, valid, millimetres = _RANGE_STATE.unpack(value)
        if valid not in (0, 1) or (valid and not 30 <= millimetres < 3000) or (not valid and millimetres):
            raise ValueError("invalid range state payload")
        return {"ticks_ms": ticks, "range_m": millimetres / 1000 if valid else None}

    def ping(self, payload):
        if self.request(link.PING, payload) != payload:
            raise ValueError("unexpected PING echo")


def run_traffic(probe, rounds, report):
    probe.wait_for(link.STARTUP_DELIMITERS)
    report["micropython_version"] = probe.hello()
    report["status_before"] = probe.status()
    if probe.capabilities & link.BATTERY_STATE:
        report["battery_state"] = probe.battery_state()
    if probe.capabilities & link.ENCODER_STATE:
        report["encoder_state"] = probe.encoder_state()
    if probe.capabilities & link.RANGE_STATE:
        report["range_state"] = probe.range_state()
    for offset in range(0, 256, link.MAX_PAYLOAD):
        probe.ping(bytes(range(offset, offset + link.MAX_PAYLOAD)))
    report["payload_byte_values"] = 256

    elapsed = []
    for index in range(rounds):
        payload = index.to_bytes(4, "little")
        start = perf_counter_ns()
        probe.ping(payload)
        elapsed.append((perf_counter_ns() - start) / 1e6)
        report["correlated_pings"] += 1

    session, sequence = probe.session, probe.sequence
    valid = bytearray(link.encode(link.PING, session, sequence + 1, b"crc"))
    valid[-2] = (valid[-2] ^ 1) or 2
    probe.wire.sendall(valid)
    probe.wire.sendall(link.encode(link.PING, session, sequence, b"replay"))
    probe.wire.sendall(b"\0\xff\xff")
    report["status_after"] = probe.status()
    probe.hello()
    probe.wire.sendall(link.encode(link.PING, session, sequence + 2, b"stale session"))
    probe.ping(b"fresh session")
    report["recovered_after_invalid_or_stale_frames"] = True

    elapsed.sort()
    report["round_trip_ms"] = {
        f"p{percentile}": elapsed[(percentile * rounds + 99) // 100 - 1]
        for percentile in (50, 95, 99)
    }


@contextmanager
def connect(path):
    deadline = monotonic() + _TIMEOUT_S
    while monotonic() < deadline:
        with socket.socket(socket.AF_UNIX) as wire:
            wire.settimeout(_TIMEOUT_S)
            try:
                wire.connect(path)
            except (FileNotFoundError, ConnectionRefusedError):
                sleep(0.03)
            else:
                yield wire
                return
    raise TimeoutError("could not connect to QEMU UART0")


def reconnect(probe, connections, path, report, *, partial):
    previous_ticks = probe.status()["ticks_ms"]
    capabilities = probe.capabilities
    stale_session, sequence = probe.session, probe.sequence + 1
    pending = link.encode(link.PING, stale_session, sequence, b"before detach")
    probe.wire.sendall(pending[:len(pending) // 2] if partial else pending)
    connections.close()
    start = monotonic()
    probe = Probe(connections.enter_context(connect(path)))
    probe.session = stale_session
    if probe.hello(resync=True) != report["micropython_version"] or probe.capabilities != capabilities:
        raise ValueError("firmware version or capabilities changed after reconnect")
    probe.wire.sendall(link.encode(link.PING, stale_session, sequence + 1, b"stale session"))
    status = probe.status()
    if status["ticks_ms"] <= previous_ticks:
        raise ValueError("device ticks did not advance across reconnect")
    report["socket_reconnections"].append({
        "interrupted": "partial_request" if partial else "unread_reply",
        "discarded_before_hello": probe.discarded_before_hello,
        "previous_ticks_ms": previous_ticks,
        "new_ticks_ms": status["ticks_ms"],
        "recovery_ms": (monotonic() - start) * 1000,
    })
    return probe


def enter_maintenance(probe, report):
    if probe.request(link.MAINTENANCE):
        raise ValueError("maintenance acknowledgement should be empty")
    probe.wait_for(b">>> ")
    probe.wire.sendall(b"while True:\r")
    probe.wait_for(b"... ")
    probe.wire.sendall(b" pass\r")
    probe.wait_for(b"... ")
    probe.wire.sendall(b"\r")
    sleep(0.1)
    probe.wire.sendall(b"\x03")
    if b"KeyboardInterrupt" not in probe.wait_for(b">>> "):
        raise ValueError("Ctrl-C did not stop the maintenance loop")
    report["maintenance_ctrl_c_restored"] = True


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("socket", help="UART0 socket of a waiting QEMU process")
    parser.add_argument("--rounds", type=int, default=10000)
    parser.add_argument("--reconnects", type=int, default=20)
    args = parser.parse_args()
    if not 1 <= args.rounds <= 10000:
        parser.error("--rounds must be between 1 and 10000")
    if not 0 <= args.reconnects <= 20:
        parser.error("--reconnects must be between 0 and 20")
    report = {"passed": False, "correlated_pings": 0, "socket_reconnections": []}
    try:
        with ExitStack() as connections:
            probe = Probe(connections.enter_context(connect(args.socket)))
            run_traffic(probe, args.rounds, report)
            for attempt in range(args.reconnects):
                probe = reconnect(probe, connections, args.socket, report, partial=attempt % 2 == 0)
            enter_maintenance(probe, report)
        report["passed"] = True
    except (OSError, ValueError, struct.error) as error:
        report["error"] = str(error)
    print(json.dumps(report, indent=2))
    return 0 if report["passed"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
