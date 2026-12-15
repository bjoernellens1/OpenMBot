import hashlib
import hmac
import socket
import struct
import threading
import unittest

from scripts import ota_wifi

KEY = bytes(range(32))
S = bytes(range(50, 66))
LABEL = b"OpenMBot Link TCP v1 "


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


class FakeRobot:
    """Independent reference server written from docs/OTA-WIFI.md; two slots, rollback state."""

    def __init__(self, key=KEY, corrupt_reply_tag=False, fail_at=None):
        self.key, self.corrupt, self.fail_at = key, corrupt_reply_tag, fail_at
        self.listener = socket.socket()
        self.listener.bind(("127.0.0.1", 0))
        self.listener.listen(4)
        self.port = self.listener.getsockname()[1]
        self.running, self.pending = "ota_0", False
        self.staged = None
        self.written = None
        self.errors = []
        self.thread = threading.Thread(target=self.serve, daemon=True)
        self.thread.start()

    def serve(self):
        while True:
            try:
                sock, _ = self.listener.accept()
            except OSError:
                return
            try:
                self.session(sock)
            except (ConnectionError, OSError) as error:
                self.errors.append(error)
            finally:
                self.drain_and_close(sock)

    @staticmethod
    def drain_and_close(sock):
        # Closing with unread client bytes makes the OS send RST, which can discard
        # the reply still in flight. Half-close, then read until the client closes.
        try:
            sock.shutdown(socket.SHUT_WR)
            sock.settimeout(2)
            while sock.recv(4096):
                pass
        except OSError:
            pass
        finally:
            sock.close()

    def reply(self, sock, state, status, extra=b""):
        payload = bytes((status,)) + extra
        head = struct.pack("<H", len(payload))
        tag = mac(state["sk"], bytes((4,)), struct.pack("<I", state["tx"]), head, payload)[:8]
        if self.corrupt:
            tag = bytes(8)
        state["tx"] += 1
        sock.sendall(head + payload + tag)

    def session(self, sock):
        sock.sendall(b"OMBT1" + S)
        answer = recv_exact(sock, 48)
        c, tag = answer[:16], answer[16:]
        if not hmac.compare_digest(tag, mac(self.key, LABEL + b"client", S, c)):
            return
        sock.sendall(mac(self.key, LABEL + b"server", c, S))
        state = {"sk": mac(self.key, LABEL + b"session", S, c), "tx": 0}
        rx, expected, received, buffer = 0, None, 0, None
        while True:
            head = recv_exact(sock, 2)
            length = struct.unpack("<H", head)[0]
            payload = recv_exact(sock, length)
            tag = recv_exact(sock, 8)
            good = mac(state["sk"], bytes((3,)), struct.pack("<I", rx), head, payload)[:8]
            if not hmac.compare_digest(tag, good):
                return
            rx += 1
            op = payload[0]
            if op == 0x11:
                self.reply(sock, state, 0, bytes((self.pending,)) + self.running.encode())
            elif op == 0x10:
                self.pending = False
                self.reply(sock, state, 0)
            elif op == 1:
                size, expected = struct.unpack("<I", payload[1:5])[0], payload[5:37]
                buffer, received = bytearray(), 0
                self.reply(sock, state, 0)
            elif op == 2:
                buffer += payload[1:]
                if self.fail_at is not None and len(buffer) >= self.fail_at:
                    self.reply(sock, state, 4)
                    return
            elif op == 3:
                if hashlib.sha256(buffer).digest() != expected or len(buffer) != size:
                    self.reply(sock, state, 5)
                    return
                self.written = bytes(buffer)
                self.reply(sock, state, 0)
                self.running = "ota_1" if self.running == "ota_0" else "ota_0"
                self.pending = True
                return

    def close(self):
        self.listener.close()


class OtaWifiTests(unittest.TestCase):
    def setUp(self):
        self.robot = FakeRobot()
        self.addCleanup(self.robot.close)
        self.image = bytes(range(256)) * 20 + b"tail"  # not a multiple of the chunk size

    def run_update(self):
        lines = []
        result = ota_wifi.run("127.0.0.1", KEY, self.image, port=self.robot.port, out=lines.append,
                              poll_s=0.01, timeout_s=5)
        return result, lines

    def test_full_update_confirms_new_slot(self):
        (label, total), lines = self.run_update()
        self.assertEqual(self.robot.written, self.image)
        self.assertEqual(label, "ota_1")
        self.assertFalse(self.robot.pending)
        self.assertTrue(any("KiB/s" in line for line in lines))

    def test_no_confirm_leaves_the_new_slot_pending_verify(self):
        lines = []
        label, _ = ota_wifi.run("127.0.0.1", KEY, self.image, port=self.robot.port, out=lines.append, confirm=False,
                                poll_s=0.01, timeout_s=5)
        self.assertEqual(self.robot.written, self.image)
        self.assertEqual(label, "ota_1")
        self.assertTrue(self.robot.pending)
        self.assertTrue(any("NOT confirmed" in line for line in lines))

    def test_record_framing_and_tag(self):
        record = ota_wifi.encode_record(KEY, 3, 7, b"\x02abc")
        self.assertEqual(record[:2], struct.pack("<H", 4))
        self.assertEqual(record[2:6], b"\x02abc")
        self.assertEqual(record[6:], mac(KEY, b"\x03", struct.pack("<I", 7), record[:2], b"\x02abc")[:8])
        with self.assertRaises(ValueError):
            ota_wifi.encode_record(KEY, 3, 0, b"")
        with self.assertRaises(ValueError):
            ota_wifi.encode_record(KEY, 3, 0, bytes(ota_wifi.MAX_PAYLOAD + 1))

    def test_wrong_key_is_rejected(self):
        with self.assertRaises((ConnectionError, OSError)):
            ota_wifi.Session.connect("127.0.0.1", bytes(32), self.robot.port)

    def test_flash_error_is_reported_and_slot_unchanged(self):
        robot = FakeRobot(fail_at=2048)
        self.addCleanup(robot.close)
        with self.assertRaises(ota_wifi.OtaError) as raised:
            ota_wifi.run("127.0.0.1", KEY, self.image, port=robot.port, out=lambda _: None,
                         poll_s=0.01, timeout_s=1)
        self.assertIn("flash", str(raised.exception))
        self.assertEqual(robot.running, "ota_0")
        self.assertIsNone(robot.written)

    def test_forged_reply_is_rejected(self):
        robot = FakeRobot(corrupt_reply_tag=True)
        self.addCleanup(robot.close)
        session = ota_wifi.Session.connect("127.0.0.1", KEY, robot.port)
        self.addCleanup(session.close)
        with self.assertRaises(ota_wifi.OtaError):
            session.state()

    def test_hash_mismatch_is_reported(self):
        session = ota_wifi.Session.connect("127.0.0.1", KEY, self.robot.port)
        self.addCleanup(session.close)
        session.call(struct.pack("<BI", 1, 4) + bytes(32))
        session.send(b"\x02abcd")
        with self.assertRaises(ota_wifi.OtaError) as raised:
            session.call(b"\x03")
        self.assertIn("SHA-256", str(raised.exception))
        self.assertIsNone(self.robot.written)


if __name__ == "__main__":
    unittest.main()
