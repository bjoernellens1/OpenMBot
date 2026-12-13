"""Exercise the boot-time OpenMBot Link app on a disposable QEMU UART0 socket."""

import argparse
import json
import secrets
import socket
import struct
from time import monotonic, perf_counter_ns, sleep

from openmbot import link


_TIMEOUT_S = 10


class Probe:
    def __init__(self, wire):
        self.wire = wire
        self.pending = bytearray()
        self.decoder = link.Decoder()
        self.session = link.NO_SESSION
        self.sequence = 0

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

    def _receive_frame(self):
        deadline = monotonic() + _TIMEOUT_S
        while True:
            for index, value in enumerate(self.pending):
                frame = self.decoder.push(value)
                if frame is not None:
                    del self.pending[:index + 1]
                    return frame
            self.pending[:] = self._read(deadline)

    def _exchange(self, operation, session, sequence, payload=b""):
        self.wire.sendall(link.encode(operation, session, sequence, payload))
        reply, token, correlated, value = self._receive_frame()
        if (reply, correlated) != (operation | link.REPLY, sequence):
            raise ValueError("unexpected reply operation or sequence")
        if operation != link.HELLO and token != session:
            raise ValueError("unexpected reply session")
        return token, value

    def hello(self):
        token, version = self._exchange(link.HELLO, link.NO_SESSION, secrets.randbits(32))
        if token in (link.NO_SESSION, self.session) or len(version) != 3:
            raise ValueError("invalid HELLO session or version")
        self.session, self.sequence = token, 0
        return ".".join(map(str, version))

    def request(self, operation, payload=b""):
        self.sequence += 1
        _, value = self._exchange(operation, self.session, self.sequence, payload)
        return value

    def status(self):
        ticks, heap = struct.unpack("<II", self.request(link.STATUS))
        return {"ticks_ms": ticks, "gc_free_bytes": heap}

    def ping(self, payload):
        if self.request(link.PING, payload) != payload:
            raise ValueError("unexpected PING echo")


def run(probe, rounds, report):
    probe.wait_for(link.STARTUP_DELIMITERS)
    report["micropython_version"] = probe.hello()
    report["status_before"] = probe.status()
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

    elapsed.sort()
    report["round_trip_ms"] = {
        f"p{percentile}": elapsed[(percentile * rounds + 99) // 100 - 1]
        for percentile in (50, 95, 99)
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("socket", help="UART0 socket of a waiting QEMU process")
    parser.add_argument("--rounds", type=int, default=10000)
    args = parser.parse_args()
    if not 1 <= args.rounds <= 10000:
        parser.error("--rounds must be between 1 and 10000")
    report = {"passed": False, "correlated_pings": 0}
    try:
        with socket.socket(socket.AF_UNIX) as wire:
            wire.settimeout(_TIMEOUT_S)
            wire.connect(args.socket)
            run(Probe(wire), args.rounds, report)
        report["passed"] = True
    except (OSError, ValueError, struct.error) as error:
        report["error"] = str(error)
    print(json.dumps(report, indent=2))
    return 0 if report["passed"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
