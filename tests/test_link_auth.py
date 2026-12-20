import hashlib
import hmac
import socket
import struct
import threading
import unittest

from openmbot import NativeRobot, link
from openmbot.link_auth import (
    AuthWire, CLIENT_TO_SERVER, SERVER_TO_CLIENT, client_handshake, decode_record, encode_record,
)
from openmbot.link_client import LinkClient

KEY = bytes(range(32))
S = bytes(range(100, 116))
C_LABEL = b"OpenMBot Link TCP v1 client"
S_LABEL = b"OpenMBot Link TCP v1 server"
SK_LABEL = b"OpenMBot Link TCP v1 session"


def mac(key, *parts):
    return hmac.new(key, b"".join(parts), hashlib.sha256).digest()


def recv_exact(sock, n):
    data = b""
    while len(data) < n:
        chunk = sock.recv(n - len(data))
        if not chunk:
            raise ConnectionError("closed")
        data += chunk
    return data


def record(sk, direction, ctr, frame, tag=None):
    head = bytes((len(frame),))
    tag = mac(sk, bytes((direction,)), struct.pack("<I", ctr), head, frame)[:8] if tag is None else tag
    return head + frame + tag


class Server:
    """Independent reference server written from the spec."""

    def __init__(self, sock, key=KEY):
        self.sock, self.key = sock, key
        self.sk = None
        self.rx = self.tx = 0

    def handshake(self):
        self.sock.sendall(b"OMBT1" + S)
        reply = recv_exact(self.sock, 48)
        c, tag = reply[:16], reply[16:]
        if not hmac.compare_digest(tag, mac(self.key, C_LABEL, S, c)):
            self.sock.close()
            return False
        self.sock.sendall(mac(self.key, S_LABEL, c, S))
        self.sk = mac(self.key, SK_LABEL, S, c)
        return True

    def read_frame(self):
        length = recv_exact(self.sock, 1)[0]
        body = recv_exact(self.sock, length + 8)
        payload, tag = body[:length], body[length:]
        want = mac(self.sk, b"\x01", struct.pack("<I", self.rx), bytes((length,)), payload)[:8]
        assert hmac.compare_digest(tag, want)
        self.rx += 1
        return payload

    def send_frame(self, frame, tag=None, ctr=None):
        ctr = self.tx if ctr is None else ctr
        self.sock.sendall(record(self.sk, 2, ctr, frame, tag))
        self.tx += 1


def pair():
    a, b = socket.socketpair()
    a.settimeout(2)
    b.settimeout(2)
    return a, b


def connect(server_key=KEY, client_key=KEY):
    a, b = pair()
    server = Server(b, server_key)
    result = {}
    thread = threading.Thread(target=lambda: result.update(ok=server.handshake()))
    thread.start()
    try:
        sk = client_handshake(a, client_key)
    except ConnectionError:
        sk = None
    thread.join()
    return a, server, sk, result["ok"]


class LinkAuthTests(unittest.TestCase):
    def test_handshake_ok_and_records_round_trip(self):
        a, server, sk, ok = connect()
        self.assertTrue(ok)
        self.assertEqual(sk, server.sk)
        wire = AuthWire(a, sk)
        wire.sendall(b"\0abc\0\0de\0")
        self.assertEqual(server.read_frame(), b"abc")
        self.assertEqual(server.read_frame(), b"de")
        server.send_frame(b"xyz")
        server.send_frame(b"q")
        self.assertEqual(wire.recv(256), b"xyz\0")
        self.assertEqual(wire.recv(256), b"q\0")
        wire.sendall(b"\0z\0")
        self.assertEqual(server.read_frame(), b"z")

    def test_wrong_key_fails_both_directions(self):
        a, server, sk, ok = connect(client_key=bytes(32))
        self.assertIsNone(sk)
        self.assertFalse(ok)
        # Client with right key against a server with another key: server closes without reply.
        a, server, sk, ok = connect(server_key=bytes(32))
        self.assertIsNone(sk)
        self.assertFalse(ok)

    def test_bad_server_proof_rejected_by_client(self):
        a, b = pair()

        def rogue():
            b.sendall(b"OMBT1" + S)
            c = recv_exact(b, 48)[:16]
            b.sendall(mac(bytes(32), S_LABEL, c, S))

        thread = threading.Thread(target=rogue)
        thread.start()
        with self.assertRaises(ConnectionError):
            client_handshake(a, KEY)
        thread.join()

    def test_tampered_tag_rejected_and_closes(self):
        a, server, sk, _ = connect()
        wire = AuthWire(a, sk)
        good = record(sk, 2, 0, b"abc")
        server.sock.sendall(good[:-1] + bytes((good[-1] ^ 1,)))
        with self.assertRaises(ConnectionError):
            wire.recv(256)
        self.assertEqual(a.fileno(), -1)

    def test_replayed_or_reordered_record_rejected(self):
        for ctrs in ((0, 0), (1,)):
            a, server, sk, _ = connect()
            wire = AuthWire(a, sk)
            for ctr in ctrs:
                server.sock.sendall(record(sk, 2, ctr, b"abc"))
            if len(ctrs) == 2:
                self.assertEqual(wire.recv(256), b"abc\0")
            with self.assertRaises(ConnectionError):
                wire.recv(256)

    def test_wrong_direction_rejected(self):
        a, server, sk, _ = connect()
        server.sock.sendall(record(sk, 1, 0, b"abc"))
        with self.assertRaises(ConnectionError):
            AuthWire(a, sk).recv(256)

    def test_bad_length_rejected(self):
        for head in (b"\0", b"\xfb"):
            a, server, sk, _ = connect()
            server.sock.sendall(head + bytes(20))
            with self.assertRaises(ConnectionError):
                AuthWire(a, sk).recv(256)
        with self.assertRaises(ValueError):
            encode_record(sk, CLIENT_TO_SERVER, 0, b"")
        with self.assertRaises(ValueError):
            encode_record(sk, CLIENT_TO_SERVER, 0, bytes(251))
        self.assertEqual(len(encode_record(sk, CLIENT_TO_SERVER, 0, bytes(250))), 259)

    def test_counter_wrap_closes(self):
        a, server, sk, _ = connect()
        wire = AuthWire(a, sk)
        wire._send_counter = 1 << 32
        with self.assertRaises(ConnectionError):
            wire.sendall(b"\0abc\0")
        self.assertEqual(a.fileno(), -1)
        with self.assertRaises(ConnectionError):
            decode_record(sk, SERVER_TO_CLIENT, 1 << 32, record(sk, 2, 0, b"abc"))

    def test_partial_records_survive_timeouts(self):
        a, server, sk, _ = connect()
        wire = AuthWire(a, sk)
        rec = record(sk, 2, 0, b"abc")
        server.sock.sendall(rec[:3])
        wire.settimeout(0.05)
        with self.assertRaises(TimeoutError):
            wire.recv(256)
        server.sock.sendall(rec[3:])
        self.assertEqual(wire.recv(256), b"abc\0")

    def test_link_client_over_auth_wire_reads_battery(self):
        a, server, sk, _ = connect()
        device = link.Device((1, 28, 0), lambda: (1, 0), lambda: (5, 77))
        decoder = link.Decoder()

        def serve():
            for _ in range(2):
                frame = None
                while frame is None:
                    for value in server.read_frame() + b"\0":
                        frame = decoder.push(value) or frame
                reply = device.reply(frame)
                server.send_frame(reply.strip(b"\0"))

        thread = threading.Thread(target=serve)
        thread.start()
        client = LinkClient(AuthWire(a, sk), timeout_s=2.0)
        client.hello()
        self.assertEqual(client.battery_state(), {"ticks_ms": 5, "battery_percent": 77})
        thread.join()

    def test_connect_tcp_rejects_bad_key(self):
        with self.assertRaises(ValueError):
            NativeRobot.connect_tcp("127.0.0.1", 1, b"short")


if __name__ == "__main__":
    unittest.main()
