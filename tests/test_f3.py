from collections import deque
import json
from pathlib import Path
import unittest
from unittest.mock import patch

from openmbot.f3 import F3Session, _FrameDecoder, _encode


FIXTURE = json.loads((Path(__file__).parent / "fixtures" / "f3-envelope.json").read_text())
REQUEST = bytes.fromhex(FIXTURE["request_body_hex"])
REQUEST_FRAME = bytes.fromhex(FIXTURE["request_frame_hex"])
REPLY = bytes.fromhex(FIXTURE["reply_body_hex"])
REPLY_FRAME = bytes.fromhex(FIXTURE["reply_frame_hex"])


class FakeSerial:
    def __init__(self, *reads):
        self.reads = deque(reads)
        self.writes = []
        self.closed = False
        self.now = 0.0

    @property
    def in_waiting(self):
        if self.reads and isinstance(self.reads[0], bytes):
            return len(self.reads[0])
        return 0

    def read(self, size):
        if not self.reads:
            self.now += self.timeout
            return b""
        chunk = self.reads.popleft()
        if isinstance(chunk, OSError):
            raise chunk
        if len(chunk) > size:
            self.reads.appendleft(chunk[size:])
        return chunk[:size]

    def write(self, data):
        self.writes.append(data)
        return len(data)

    def close(self):
        self.closed = True


class FrameTests(unittest.TestCase):
    def test_synthetic_fixture(self):
        self.assertEqual(_encode(REQUEST), REQUEST_FRAME)
        self.assertEqual(list(_FrameDecoder().feed(REPLY_FRAME)), [REPLY])

    def test_uint16_length_bounds(self):
        body = b"\x05" * 0xFFFF
        frame = _encode(body)
        self.assertEqual(frame[:4], bytes.fromhex("f3 f1 ff ff"))
        self.assertEqual(list(_FrameDecoder().feed(frame)), [body])
        with self.assertRaises(ValueError):
            _encode(body + b"\x05")

    def test_recovers_after_bad_header_checksum_and_footer(self):
        for damaged_offset in (1, -2, -1):
            with self.subTest(damaged_offset=damaged_offset):
                damaged = bytearray(REPLY_FRAME)
                damaged[damaged_offset] ^= 1
                data = b"noise" + damaged + REPLY_FRAME
                self.assertEqual(list(_FrameDecoder().feed(data)), [REPLY])


class SessionTests(unittest.TestCase):
    def exchange(self, port, session, request=REQUEST, *, max_reply_body_bytes=16):
        with patch("openmbot.f3.monotonic", side_effect=lambda: port.now):
            return session.exchange(
                request, reply_prefix=request, max_reply_body_bytes=max_reply_body_bytes
            )

    def test_fragmented_reply_and_unrelated_frames(self):
        port = FakeSerial(b"noise" + _encode(b"\x42\x16"), *(bytes([b]) for b in REPLY_FRAME))
        session = F3Session(port)
        self.assertEqual(self.exchange(port, session, max_reply_body_bytes=len(REPLY)), REPLY)
        self.assertEqual(port.writes, [REQUEST_FRAME])
        self.assertFalse(port.closed)

    def test_bad_reply_limits_fail_before_writing(self):
        port = FakeSerial(REPLY_FRAME)
        session = F3Session(port)
        for limit in (True, 1, 5.0, 0x10000):
            with self.subTest(limit=limit), self.assertRaisesRegex(ValueError, "F3 reply limit"):
                self.exchange(port, session, max_reply_body_bytes=limit)
        self.assertEqual(port.writes, [])
        self.assertEqual(self.exchange(port, session), REPLY)

    def test_oversized_header_retires_session_before_reading_body(self):
        # A valid-looking reply inside the oversized body is still part of that body.
        oversized_header = bytes.fromhex("f3 f1 ff ff")
        port = FakeSerial(oversized_header[:2], oversized_header[2:], REPLY_FRAME)
        session = F3Session(port)
        with self.assertRaisesRegex(ValueError, "declares 65535 body bytes, limit is 16"):
            self.exchange(port, session)
        self.assertTrue(port.closed)
        self.assertEqual(list(port.reads), [REPLY_FRAME])
        with self.assertRaises(ConnectionError):
            self.exchange(port, session)
        self.assertEqual(port.writes, [REQUEST_FRAME])

    def test_bad_header_checksum_cannot_trigger_oversize_error(self):
        bad_header = bytes.fromhex("f3 f0 ff ff")
        port = FakeSerial(bad_header + REPLY_FRAME)
        session = F3Session(port)
        self.assertEqual(self.exchange(port, session), REPLY)

    def test_timeout_closes_session_and_blocks_retry(self):
        port = FakeSerial(REPLY_FRAME[:-1])
        session = F3Session(port, timeout_s=0.1)
        with self.assertRaises(TimeoutError):
            self.exchange(port, session)
        with self.assertRaises(ConnectionError):
            self.exchange(port, session)
        self.assertTrue(port.closed)
        self.assertEqual(port.writes, [REQUEST_FRAME])

    def test_matching_reply_after_deadline_is_rejected(self):
        port = FakeSerial(REPLY_FRAME)
        session = F3Session(port, timeout_s=0.1)
        read = port.read

        def delayed_read(size):
            port.now += 0.11
            return read(size)

        with patch.object(port, "read", side_effect=delayed_read):
            with self.assertRaises(TimeoutError):
                self.exchange(port, session)
        self.assertTrue(port.closed)

    def test_reconnect_discards_partial_state_and_sends_only_new_request(self):
        old_port = FakeSerial(REPLY_FRAME[:4], OSError("USB detached"))
        session = F3Session(old_port)
        with self.assertRaisesRegex(OSError, "USB detached"):
            self.exchange(old_port, session)
        self.assertTrue(old_port.closed)
        self.assertEqual(old_port.writes, [REQUEST_FRAME])

        fresh_request = b"\x42\x18"
        fresh_reply = fresh_request + b"new"
        fresh_port = FakeSerial(REPLY_FRAME[4:] + REPLY_FRAME + _encode(fresh_reply))
        reconnected = F3Session(fresh_port)
        self.assertEqual(fresh_port.writes, [])
        self.assertEqual(self.exchange(fresh_port, reconnected, fresh_request), fresh_reply)
        self.assertEqual(fresh_port.writes, [_encode(fresh_request)])
        reconnected.close()
        self.assertTrue(fresh_port.closed)

    def test_short_write_retires_session(self):
        port = FakeSerial()
        session = F3Session(port)
        with patch.object(port, "write", return_value=len(REQUEST_FRAME) - 1) as write:
            with self.assertRaisesRegex(OSError, "Incomplete F3 request write"):
                self.exchange(port, session)
            write.assert_called_once_with(REQUEST_FRAME)
        self.assertTrue(port.closed)

    def test_overlapping_exchange_is_rejected_without_writing(self):
        port = FakeSerial(REPLY_FRAME)
        session = F3Session(port)
        write = port.write

        def write_with_overlap(data):
            with self.assertRaisesRegex(RuntimeError, "Another F3 exchange is active"):
                session.exchange(b"second", reply_prefix=b"second", max_reply_body_bytes=16)
            return write(data)

        with patch.object(port, "write", side_effect=write_with_overlap):
            self.assertEqual(self.exchange(port, session), REPLY)
        self.assertEqual(port.writes, [REQUEST_FRAME])
