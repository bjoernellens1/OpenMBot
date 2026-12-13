"""Opt-in ESP-NOW peer and optional outbound TLS telemetry for Connected Core."""

import errno
import struct

# MicroPython freezes these modules at the top level. CPython uses the package.
if __name__ == "connected_board":
    from connected import Peer, Telemetry
else:
    from .connected import Peer, Telemetry


CHANNEL = 6
_TAG_BYTES = 16


def _client_context(ca):
    micropython = __name__ == "connected_board"
    if micropython:
        import tls as ssl
    else:
        import ssl

    context = ssl.SSLContext(ssl.PROTOCOL_TLS_CLIENT)
    context.verify_mode = ssl.CERT_REQUIRED
    if micropython:
        context.load_verify_locations(ca)
    else:
        context.load_verify_locations(cadata=ca)
    retry_errors = tuple(getattr(ssl, name) for name in ("SSLWantReadError", "SSLWantWriteError")
                         if hasattr(ssl, name))
    return context, retry_errors


class TlsMirror:
    """Keep at most one partially written frame on an authenticated TLS stream."""

    def __init__(self, stream, retry_errors=()):
        self.stream = stream
        self.pending = b""
        self.dropped = 0
        self._retry_errors = retry_errors

    @classmethod
    def connect(cls, endpoint, hostname, ca):
        import socket

        if not hostname or not ca:
            raise ValueError("the TLS mirror requires a server name and CA")
        context, retry_errors = _client_context(ca)
        connection = socket.socket()
        stream = None
        try:
            connection.settimeout(4)
            connection.connect(endpoint)
            stream = context.wrap_socket(connection, server_hostname=hostname)
            stream.setblocking(False)
            return cls(stream, retry_errors)
        except Exception:
            (stream if stream is not None else connection).close()
            raise

    def offer(self, data):
        if not 0 < len(data) < 250:
            raise ValueError("invalid TLS telemetry frame length")
        if self.stream is None or self.pending:
            self.dropped += 1
            return
        self.pending = struct.pack("<H", len(data)) + data
        self.pump()

    def pump(self):
        if not self.pending:
            return
        try:
            written = self.stream.write(self.pending)
        except OSError as error:
            if isinstance(error, self._retry_errors) or (error.args and error.args[0] == errno.EAGAIN):
                return
            self.dropped += 1
            self.close()
        else:
            if written:
                self.pending = self.pending[written:]

    def close(self):
        stream, self.stream = self.stream, None
        self.pending = b""
        if stream is not None:
            stream.close()


class Connected:
    """Run bounded telemetry steps from an explicitly enabled board program."""

    def __init__(self, station, peer_mac, pmk, lmk, *, rate=20, mirror=None):
        import espnow
        import native_core
        import network
        import os

        if (len(peer_mac) != 6 or peer_mac == bytes(6) or peer_mac[0] & 1
                or len(pmk) != 16 or len(lmk) != 16
                or pmk == bytes(16) or lmk == bytes(16) or pmk == lmk):
            raise ValueError("use a unicast peer and distinct nonzero 16-byte keys")
        if not station.active() or station.config("channel") != CHANNEL:
            raise ValueError("the station must be active on the configured Connected channel")
        self._session = Peer(lambda: int.from_bytes(os.urandom(8), "little") or 1)
        self._telemetry = Telemetry(self._session, rate)
        self._core = native_core
        self._message_key = native_core.radio_mac(lmk, b"OpenMBot C7 message authentication v1")
        self._station = station
        self._mirror = mirror
        self._observer = None if mirror is None else mirror.offer
        self._peer_mac = bytes(peer_mac)
        self._next_channel_check = 0
        self.send_failures = 0
        self.rejected_packets = 0
        radio = espnow.ESPNow()
        if radio.active():
            raise RuntimeError("another ESP-NOW program already owns the radio")
        radio.active(True)
        try:
            radio.set_pmk(pmk)
            radio.add_peer(self._peer_mac, lmk=lmk, channel=CHANNEL, ifidx=network.WLAN.IF_STA, encrypt=True)
            if radio.peer_count() != (1, 1):
                raise RuntimeError("encrypted Connected peer was not installed")
        except Exception:
            radio.active(False)
            raise
        self._radio = radio

    def _send(self, packet):
        if packet is not None:
            try:
                tag = self._core.radio_mac(self._message_key, packet)[:_TAG_BYTES]
                sent = self._radio.send(self._peer_mac, packet + tag, False)
            except OSError:
                sent = False
            self.send_failures += not sent

    def step(self, observe=None):
        if self._radio is None:
            raise RuntimeError("Connected radio is closed")
        now = self._core.monotonic_us()
        if now >= self._next_channel_check:
            self._next_channel_check = now + 500_000
            if not self._station.active() or self._station.config("channel") != CHANNEL:
                self.close()
                raise RuntimeError("Connected station left the configured channel")
        if self._mirror is not None:
            self._mirror.pump()
        for _ in range(4):
            source, data = self._radio.irecv(0)
            if source is None:
                break
            if source == self._peer_mac:
                if not self._core.radio_verify(self._message_key, data):
                    self.rejected_packets += 1
                    continue
                reply, update, _ = self._session.receive(data[:-_TAG_BYTES], self._core.monotonic_us())
                self._send(reply)
                if update is not None and observe is not None:
                    observe(update)
        for packet in self._telemetry.publish(self._core.monotonic_us(), self._core.radio_state, self._observer):
            self._send(packet)

    def close(self):
        radio, self._radio = self._radio, None
        if radio is not None:
            radio.active(False)
        if self._mirror is not None:
            self._mirror.close()
