"""Exercise the boot-time OpenMBot Link app on a disposable QEMU UART0 socket."""

import argparse
from contextlib import ExitStack, contextmanager
import json
import socket
import struct
from time import monotonic, perf_counter_ns, sleep

from openmbot import link
from openmbot.link_client import LinkClient as Probe
from scripts.qemu_console import local_socket_address


_TIMEOUT_S = 10


def run_traffic(probe, rounds, report, *, wait_for_startup=True):
    if wait_for_startup:
        probe.wait_for(link.STARTUP_DELIMITERS)
    report["micropython_version"] = probe.hello()
    report["status_before"] = probe.status()
    if probe.capabilities & link.BATTERY_STATE:
        report["battery_state"] = probe.battery_state()
    if probe.capabilities & link.ENCODER_STATE:
        report["encoder_state"] = probe.encoder_state()
    if probe.capabilities & link.RANGE_STATE:
        report["range_state"] = probe.range_state()
    if probe.capabilities & link.IMU_STATE:
        report["imu_state"] = probe.imu_state()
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
    report["round_trip_ms"]["max"] = elapsed[-1]


@contextmanager
def connect(path):
    deadline = monotonic() + _TIMEOUT_S
    while monotonic() < deadline:
        with socket.socket(socket.AF_UNIX) as wire:
            wire.settimeout(_TIMEOUT_S)
            try:
                with local_socket_address(path) as address:
                    wire.connect(address)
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


def enter_maintenance(probe, report, *, interrupt_startup=False):
    if probe.request(link.MAINTENANCE):
        raise ValueError("maintenance acknowledgement should be empty")
    if interrupt_startup:
        # A running main.py can keep the VM from reaching the prompt.
        probe.wire.sendall(b"\x03")
        if b"KeyboardInterrupt" not in probe.wait_for(b">>> "):
            raise ValueError("Ctrl-C did not stop the native startup program")
        report["busy_startup_interrupted"] = True
    else:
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
