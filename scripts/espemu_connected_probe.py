"""Exercise the Connected image's Wi-Fi and TLS client with a local emulator AP."""

import argparse
from concurrent.futures import ThreadPoolExecutor
from datetime import datetime, timezone
import hashlib
import json
import os
from pathlib import Path
import shutil
import socket
import ssl
import struct
import subprocess
from tempfile import TemporaryDirectory
from time import monotonic, sleep

from openmbot import link
from openmbot.connected import HEADER, STATE, STATE_FIELDS, VERSION
from scripts.probe_link_qemu import Probe, enter_maintenance
from scripts.qemu_console import read_console, send_program
from scripts.qemu_core_probe import _enter_raw


_GATEWAY = "10.62.0.1"
_HOSTNAME = "connected.test"
_SSID = "openmbot-witness"
_PASSWORD = "openmbot-fixture"
_RATES = (10, 20, 50)
_GUEST = """
import espnow, json, machine, native_core, network, time
from connected import Peer, Telemetry
from connected_board import CHANNEL, Connected, TlsMirror
try:
    import native_motion
except ImportError:
    native_motion = None

machine.RTC().datetime(clock)
control_before = native_motion.health() if native_motion else None
station = network.WLAN(network.WLAN.IF_STA)
station.active(True)
station.config(channel=CHANNEL)
peer = Connected(station, b'\\x02\\xa0\\x00\\x00\\x00\\x01', bytes(range(1, 17)), bytes(range(17, 33)))
radio = espnow.ESPNow()
encrypted_count = radio.peer_count()
peer_health = None
if hasattr(peer, 'health'):
    until = native_core.monotonic_us() + 650000
    while native_core.monotonic_us() < until:
        peer.step()
        time.sleep_ms(2)
    peer_health = peer.health()
station.config(channel=CHANNEL + 1)
try:
    until = native_core.monotonic_us() + 600000
    while native_core.monotonic_us() < until:
        peer.step()
        time.sleep_ms(10)
except RuntimeError as error:
    channel_closed = str(error) == 'Connected station left the configured channel' and not radio.active()
else:
    channel_closed = False
finally:
    peer.close()

def associate():
    station.connect(ssid, password)
    for _ in range(120):
        if station.isconnected():
            return station.config('channel')
        time.sleep_ms(100)
    raise RuntimeError('virtual station did not associate')

channel = associate()

def rejects(name, authority, reason):
    try:
        bad = TlsMirror.connect(endpoint, name, authority)
    except ValueError as error:
        if reason in str(error):
            return True
        raise
    bad.close()
    raise RuntimeError('firmware accepted an invalid TLS identity')

wrong_name = rejects('wrong.test', ca, 'does not match with the expected CN')
wrong_ca = rejects(hostname, untrusted_ca, 'not correctly signed by the trusted CA')

reports = []
for rate in rates:
    if reports:
        station.disconnect()
        for _ in range(50):
            if not station.isconnected():
                break
            time.sleep_ms(20)
        else:
            raise RuntimeError('virtual station did not disconnect')
        assert associate() == channel
    mirror = TlsMirror.connect(endpoint, hostname, ca)
    telemetry = Telemetry(Peer(lambda: rate), rate)
    offered = 0
    def observe(packet):
        global offered
        offered += 1
        mirror.offer(packet)
    until = native_core.monotonic_us() + 1200000
    try:
        while native_core.monotonic_us() < until:
            now = native_core.monotonic_us()
            telemetry.publish(now, native_core.radio_state, observe)
            mirror.pump()
            time.sleep_ms(2)
        until = native_core.monotonic_us() + 200000
        while mirror.pending and native_core.monotonic_us() < until:
            mirror.pump()
            time.sleep_ms(2)
        reports.append({'offered_hz': rate, 'offered': offered, 'skipped': telemetry.skipped,
                        'dropped': mirror.dropped, 'drained': mirror.stream is not None and not mirror.pending})
    finally:
        mirror.close()
station.active(False)
control = None
if native_motion:
    control_after = native_motion.health()
    control = {'watchdog_healthy': control_before[0] and control_after[0],
               'ticks': control_after[2] - control_before[2],
               'disarmed_maintenance': (control_before[5], control_before[6]) == (0, True)
                                       and (control_after[5], control_after[6]) == (0, True)}
print(json.dumps({'encrypted_peer_count': encrypted_count, 'radio_closed_on_channel_change': channel_closed,
                  'espnow_unpaired_health': peer_health,
                  'wifi_channel': channel, 'wrong_hostname_rejected': wrong_name,
                  'untrusted_ca_rejected': wrong_ca, 'motion_control': control, 'runs': reports}))
"""


def _certificates(working):
    def run(*arguments):
        subprocess.run(["openssl", *arguments], cwd=working, check=True, capture_output=True, timeout=15)

    def root(stem, name):
        run("req", "-x509", "-newkey", "rsa:2048", "-nodes", "-days", "1", "-subj", f"/CN={name}",
            "-keyout", f"{stem}.key", "-out", f"{stem}.pem", "-addext", "basicConstraints=critical,CA:TRUE",
            "-addext", "keyUsage=critical,keyCertSign")
        return ssl.PEM_cert_to_DER_cert((working / f"{stem}.pem").read_text())

    ca = root("ca", "OpenMBot Test CA")
    untrusted_ca = root("untrusted", "OpenMBot Unrelated Test CA")
    run("req", "-newkey", "rsa:2048", "-nodes", "-subj", f"/CN={_HOSTNAME}",
        "-keyout", "server.key", "-out", "server.csr")
    (working / "extensions").write_text(f"subjectAltName=DNS:{_HOSTNAME}\nextendedKeyUsage=serverAuth\n")
    run("x509", "-req", "-in", "server.csr", "-CA", "ca.pem", "-CAkey", "ca.key", "-set_serial", "1",
        "-days", "1", "-extfile", "extensions", "-out", "server.pem")
    context = ssl.SSLContext(ssl.PROTOCOL_TLS_SERVER)
    context.load_cert_chain(working / "server.pem", working / "server.key")
    return context, ca, untrusted_ca


def _receive(listener, context, *, check_rejection=True, phases=None, on_phase=None, abort_at=None,
             slow_peer=None):
    for reason in ("wrong name", "untrusted CA") if check_rejection else ():
        client, _ = listener.accept()
        with client:
            client.settimeout(8)
            try:
                context.wrap_socket(client, server_side=True).close()
            except ssl.SSLError:
                pass
            else:
                raise RuntimeError(f"the TLS connection with {reason} completed")

    runs = []
    header = struct.Struct(HEADER)
    state = struct.Struct(STATE_FIELDS)
    if phases is None:
        phases = [(rate, rate) for rate in _RATES]
    for rate, epoch in phases:
        slow = slow_peer is not None and epoch == slow_peer["epoch"]
        primer = bytes(slow_peer["primer_bytes"]) if slow else None
        limit = rate * slow_peer["duration_us"] // 1_000_000 + 1 if slow else 2 * rate
        primers = 0
        client, _ = listener.accept()
        with client:
            client.settimeout(8)
            with context.wrap_socket(client, server_side=True) as tls:
                protocol = tls.version()
                with tls.makefile("rb") as stream:
                    last_sequence = last_time = received = 0
                    first_time = None
                    intervals = []
                    while length := stream.read(2):
                        if len(length) != 2:
                            raise ValueError("truncated TLS telemetry frame length")
                        size = int.from_bytes(length, "little")
                        if slow and size == len(primer) and not received:
                            if stream.read(size) != primer or primers >= slow_peer["primer_limit"]:
                                raise ValueError("invalid slow-peer TLS primer")
                            primers += 1
                            if primers == 1:
                                sleep(slow_peer["pause_s"])
                            continue
                        if size != header.size + state.size:
                            raise ValueError("unexpected TLS telemetry frame length")
                        packet = stream.read(size)
                        if len(packet) != size:
                            raise ValueError("truncated TLS telemetry frame")
                        version, kind, source, destination, sequence, timestamp = header.unpack_from(packet)
                        data = state.unpack_from(packet, header.size)
                        if ((version, kind, source, destination) != (VERSION, STATE, epoch, 0)
                                or sequence <= last_sequence or timestamp <= last_time
                                or data[:4] != (0,) * 4 or data[8:12] != (65535,) * 4 or data[-1] != 0):
                            raise ValueError("TLS telemetry did not preserve the native unavailable snapshot")
                        if received:
                            intervals.append(timestamp - last_time)
                        else:
                            first_time = timestamp
                        last_sequence, last_time = sequence, timestamp
                        received += 1
                        if abort_at == (epoch, received):
                            # Reset the TCP connection while the TLS stream is active.
                            tls.setsockopt(socket.SOL_SOCKET, socket.SO_LINGER, struct.pack("ii", 1, 0))
                            break
                        if received > limit:
                            raise ValueError("TLS telemetry exceeded the bounded sampling window")
                    if received < rate // 2:
                        raise RuntimeError(f"only {received} TLS telemetry states received at {rate} Hz")
        intervals.sort()
        runs.append({"offered_hz": rate, "received_states": received, "tls_version": protocol,
                     "first_state_us": first_time, "last_state_us": last_time,
                     "guest_interval_p95_us": intervals[(95 * len(intervals) - 1) // 100]})
        if slow:
            runs[-1]["received_primers"] = primers
        if on_phase is not None:
            on_phase()
    return runs


def _connect(address, process):
    deadline = monotonic() + 6
    while process.poll() is None and monotonic() < deadline:
        try:
            return socket.create_connection(address, timeout=1)
        except ConnectionRefusedError:
            sleep(0.03)
    raise RuntimeError("emulator did not open its loopback UART0")


def _guest(emulator, working, image, port, ca, untrusted_ca):
    with socket.socket() as reserve:
        reserve.bind(("127.0.0.1", 0))
        address = reserve.getsockname()
    command = [emulator, "--chip", "esp32", "--firmware", str(image), "--psram-size", "4M",
               "--net", "user,net=10.62.0.0/24", "--uart-tcp", f"{address[0]}:{address[1]}",
               "--wifi-ssid", _SSID, "--wifi-password", _PASSWORD, "--wifi-auth", "wpa2-psk", "--timeout", "50s"]
    env = dict(os.environ, ESP_EMU_DISABLE_AUTOUPDATES="1", NO_COLOR="1")
    with (working / "emulator.log").open("wb") as log, subprocess.Popen(
        command, cwd=working, env=env, stdin=subprocess.DEVNULL, stdout=log, stderr=log,
    ) as process:
        try:
            with _connect(address, process) as console:
                probe = Probe(console)
                probe.wait_for(link.STARTUP_DELIMITERS)
                version = probe.hello()
                enter_maintenance(probe, {})
                _enter_raw(console)
                utc = datetime.now(timezone.utc)
                settings = {"clock": (utc.year, utc.month, utc.day, utc.weekday(), utc.hour, utc.minute, utc.second, 0),
                            "ssid": _SSID, "password": _PASSWORD, "endpoint": (_GATEWAY, port),
                            "hostname": _HOSTNAME, "ca": ca, "untrusted_ca": untrusted_ca, "rates": _RATES}
                send_program(console, "".join(f"{key} = {value!r}\n" for key, value in settings.items()) + _GUEST)
                response = read_console(console, b"\x04>", "Connected Wi-Fi TLS witness", timeout_s=40)
                if not (response.startswith(b"OK") and response.endswith(b"\x04\x04>")):
                    raise RuntimeError(response.split(b"\x04")[-2].decode(errors="replace").strip())
                return version, json.loads(response[2:-3])
        finally:
            if process.poll() is None:
                process.terminate()
                try:
                    process.wait(timeout=2)
                except subprocess.TimeoutExpired:
                    process.kill()
                    process.wait(timeout=2)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--emulator", required=True, help="Espressif ESP Emulator executable")
    parser.add_argument("--flash", required=True, type=Path, help="prepared 8 MiB emulated Connected flash")
    parser.add_argument("--require-peer-health", action="store_true", help="require ESP-NOW peer diagnostics")
    args = parser.parse_args()
    report = {"passed": False}
    try:
        emulator = shutil.which(args.emulator)
        if emulator is None or args.flash.stat().st_size != 8 * 1024 * 1024:
            raise ValueError("the witness requires ESP Emulator and an 8 MiB emulated Connected image")
        report["emulator_version"] = subprocess.check_output(
            [emulator, "--version"], stderr=subprocess.DEVNULL, timeout=5, text=True,
        ).strip()
        base = hashlib.sha256(args.flash.read_bytes()).digest()
        with TemporaryDirectory(prefix="mbot-wifi-") as name, socket.socket() as listener:
            working = Path(name)
            image = working / "flash.bin"
            shutil.copyfile(args.flash, image)
            context, ca, untrusted_ca = _certificates(working)
            listener.bind(("127.0.0.1", 0))
            listener.listen(1)
            listener.settimeout(30)
            with ThreadPoolExecutor(1) as pool:
                receiver = pool.submit(_receive, listener, context)
                try:
                    report["micropython_version"], report["firmware"] = _guest(
                        str(Path(emulator).resolve()), working, image, listener.getsockname()[1], ca, untrusted_ca,
                    )
                    report["tls_receiver"] = receiver.result(timeout=12)
                finally:
                    listener.close()
        firmware = report["firmware"]
        if (firmware["encrypted_peer_count"] != [1, 1] or not firmware["radio_closed_on_channel_change"]
                or not firmware["wrong_hostname_rejected"] or not firmware["untrusted_ca_rejected"]
                or any(not run["drained"] for run in firmware["runs"])):
            raise RuntimeError("firmware radio configuration, certificate verification or TLS drain failed")
        peer_health = firmware["espnow_unpaired_health"]
        if args.require_peer_health and peer_health is None:
            raise RuntimeError("ESP-NOW peer diagnostics are unavailable")
        if peer_health is not None and (not peer_health["radio_active"] or peer_health["clock_offset_us"] is not None
                                        or any(peer_health["accepted_packets"].values())
                                        or peer_health["queued_packets"]["probe"] + peer_health["queue_failures"] < 2):
            raise RuntimeError(f"unexpected connected diagnostics without a remote peer: {peer_health}")
        control = firmware["motion_control"]
        if control is not None and not (control["watchdog_healthy"] and control["disarmed_maintenance"] and control["ticks"] > 0):
            raise RuntimeError("motion control stopped or left disarmed maintenance during Wi-Fi telemetry")
        for sent, received in zip(firmware["runs"], report["tls_receiver"], strict=True):
            if sent["offered_hz"] != received["offered_hz"] or sent["offered"] - sent["dropped"] != received["received_states"]:
                raise RuntimeError("firmware and receiver disagree on the TLS frame count")
        if hashlib.sha256(args.flash.read_bytes()).digest() != base:
            raise RuntimeError("source flash image changed")
        report["passed"] = True
    except (OSError, RuntimeError, ValueError, subprocess.SubprocessError) as error:
        report["error"] = str(error)
    print(json.dumps(report, indent=2))
    return 0 if report["passed"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
