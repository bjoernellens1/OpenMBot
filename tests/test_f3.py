import json
from pathlib import Path
import unittest
from unittest.mock import PropertyMock, patch

from openmbot.f3 import F3Session, _FrameDecoder, _encode
from openmbot.virtual_serial import VirtualSerial


FIXTURE = json.loads((Path(__file__).parent / "fixtures" / "f3-envelope.json").read_text())
REQUEST = bytes.fromhex(FIXTURE["request_body_hex"])
REQUEST_FRAME = bytes.fromhex(FIXTURE["request_frame_hex"])
REPLY = bytes.fromhex(FIXTURE["reply_body_hex"])
REPLY_FRAME = bytes.fromhex(FIXTURE["reply_frame_hex"])


def scripted_port(*events):
    requests = []

    def peer(data, port):
        requests.append(data)
        for delay_s, chunk in events:
            if chunk is None:
                port.disconnect(delay_s=delay_s)
            else:
                port.queue_rx(chunk, delay_s=delay_s)

    return VirtualSerial(peer), requests


class VirtualSerialTests(unittest.TestCase):
    def test_partial_read_waits_for_either_size_or_timeout(self):
        port, _ = scripted_port()
        port.timeout = 0.05
        port.queue_rx(b"second", delay_s=0.1)
        port.queue_rx(b"a", delay_s=0.02)
        port.queue_rx(b"b", delay_s=0.02)
        self.assertEqual(port.in_waiting, 0)
        self.assertEqual(port.read(4), b"ab")
        self.assertAlmostEqual(port.monotonic(), 0.05)
        self.assertEqual(port.read(3), b"sec")
        self.assertAlmostEqual(port.monotonic(), 0.1)
        self.assertEqual(port.in_waiting, 3)
        self.assertEqual(port.read(3), b"ond")
        self.assertAlmostEqual(port.monotonic(), 0.1)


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
    def exchange(self, session, request=REQUEST, *, max_reply_body_bytes=16):
        return session.exchange(
            request, reply_prefix=request, max_reply_body_bytes=max_reply_body_bytes
        )

    def test_partial_timeout_configuration_failure_closes_port(self):
        port, requests = scripted_port()
        with patch.object(VirtualSerial, "write_timeout", new_callable=PropertyMock, create=True) as setting:
            setting.side_effect = OSError("timeout configuration failed")
            with patch.object(port, "close", wraps=port.close) as close:
                with self.assertRaisesRegex(OSError, "timeout configuration failed"):
                    F3Session(port, timeout_s=0.1)
                close.assert_called_once_with()
        self.assertAlmostEqual(port.timeout, 0.05)
        self.assertFalse(port.is_open)
        self.assertEqual(requests, [])

    def test_invalid_configuration_leaves_port_with_caller(self):
        port, requests = scripted_port()
        with self.assertRaisesRegex(ValueError, "F3 timeout"):
            F3Session(port, timeout_s=0)
        self.assertTrue(port.is_open)
        self.assertEqual((port.timeout, port.write_timeout), (0.0, 0.0))
        self.assertEqual(requests, [])

    def test_fragmented_reply_and_unrelated_frames(self):
        fragments = ((i / 1000, bytes([value])) for i, value in enumerate(REPLY_FRAME, 1))
        port, requests = scripted_port((0, b"noise" + _encode(b"\x42\x16")), *fragments)
        session = F3Session(port, clock=port.monotonic)
        self.assertEqual(port.in_waiting, 0)
        self.assertEqual(self.exchange(session, max_reply_body_bytes=len(REPLY)), REPLY)
        self.assertEqual(requests, [REQUEST_FRAME])
        self.assertTrue(port.is_open)
        self.assertAlmostEqual(port.monotonic(), len(REPLY_FRAME) / 1000)

    def test_bad_reply_limits_fail_before_writing(self):
        port, requests = scripted_port((0, REPLY_FRAME))
        session = F3Session(port, clock=port.monotonic)
        for limit in (True, 1, 5.0, 0x10000):
            with self.subTest(limit=limit), self.assertRaisesRegex(ValueError, "F3 reply limit"):
                self.exchange(session, max_reply_body_bytes=limit)
        self.assertEqual(requests, [])
        self.assertEqual(self.exchange(session), REPLY)

    def test_oversized_header_retires_session_before_reading_body(self):
        # A valid-looking reply inside the oversized body is still part of that body.
        oversized_header = bytes.fromhex("f3 f1 ff ff")
        port, requests = scripted_port(
            (0, oversized_header[:2]), (0.01, oversized_header[2:]), (0.04, REPLY_FRAME)
        )
        session = F3Session(port, clock=port.monotonic)
        with self.assertRaisesRegex(ValueError, "declares 65535 body bytes, limit is 16"):
            self.exchange(session)
        self.assertFalse(port.is_open)
        self.assertAlmostEqual(port.monotonic(), 0.01)
        with self.assertRaises(ConnectionError):
            self.exchange(session)
        self.assertEqual(requests, [REQUEST_FRAME])

    def test_bad_header_checksum_cannot_trigger_oversize_error(self):
        bad_header = bytes.fromhex("f3 f0 ff ff")
        port, _ = scripted_port((0, bad_header + REPLY_FRAME))
        session = F3Session(port, clock=port.monotonic)
        self.assertEqual(self.exchange(session), REPLY)

    def test_lost_fragment_closes_session_and_blocks_retry(self):
        port, requests = scripted_port((0, REPLY_FRAME[:-1]))
        session = F3Session(port, timeout_s=0.1, clock=port.monotonic)
        with self.assertRaises(TimeoutError):
            self.exchange(session)
        with self.assertRaises(ConnectionError):
            self.exchange(session)
        self.assertFalse(port.is_open)
        self.assertEqual(requests, [REQUEST_FRAME])

    def test_entire_reply_can_be_dropped(self):
        port, requests = scripted_port()
        session = F3Session(port, timeout_s=0.1, clock=port.monotonic)
        with self.assertRaises(TimeoutError):
            self.exchange(session)
        self.assertAlmostEqual(port.monotonic(), 0.1)
        self.assertFalse(port.is_open)
        self.assertEqual(requests, [REQUEST_FRAME])

    def test_silent_probe_retains_port_with_one_deadline_for_both_writes(self):
        preamble = _encode(b"online")
        writes = []

        def peer(data, port):
            writes.append((data, port.write_timeout))
            if data == preamble:
                # Advance the clock during the first write.
                port.queue_rx(b"x", delay_s=0.02)
                port.read(1)
            if len(writes) == 3:
                port.queue_rx(REPLY_FRAME)

        port = VirtualSerial(peer)
        session = F3Session(port, timeout_s=0.1, clock=port.monotonic)
        reply = session._probe(
            REQUEST, preamble=preamble, reply_prefix=REQUEST,
            max_reply_body_bytes=16, deadline=0.04,
        )
        self.assertIsNone(reply)
        self.assertTrue(port.is_open)
        self.assertAlmostEqual(port.monotonic(), 0.04)
        self.assertEqual(self.exchange(session), REPLY)
        self.assertEqual([frame for frame, _ in writes], [preamble, REQUEST_FRAME, REQUEST_FRAME])
        for (_, timeout), expected in zip(writes, (0.04, 0.02, 0.1)):
            self.assertAlmostEqual(timeout, expected)

    def test_probe_retires_on_disconnect_or_oversized_reply(self):
        preamble = _encode(b"online")
        for chunk, error in ((None, OSError), (bytes.fromhex("f3 f1 ff ff"), ValueError)):
            with self.subTest(chunk=chunk):
                def peer(data, port):
                    if data == REQUEST_FRAME:
                        if chunk is None:
                            port.disconnect(delay_s=0.01)
                        else:
                            port.queue_rx(chunk)

                port = VirtualSerial(peer)
                session = F3Session(port, clock=port.monotonic)
                with self.assertRaises(error):
                    session._probe(
                        REQUEST, preamble=preamble, reply_prefix=REQUEST,
                        max_reply_body_bytes=16, deadline=0.05,
                    )
                self.assertFalse(port.is_open)
                with self.assertRaises(ConnectionError):
                    self.exchange(session)

    def test_probe_short_write_retires_before_sending_request(self):
        port, _ = scripted_port()
        session = F3Session(port, clock=port.monotonic)
        preamble = _encode(b"online")
        with patch.object(port, "write", return_value=len(preamble) - 1) as write:
            with self.assertRaisesRegex(OSError, "Incomplete F3 request write"):
                session._probe(
                    REQUEST, preamble=preamble, reply_prefix=REQUEST,
                    max_reply_body_bytes=16, deadline=0.05,
                )
            write.assert_called_once_with(preamble)
        self.assertFalse(port.is_open)

    def test_timeout_budget_bounds_poll_after_late_fragment(self):
        port, requests = scripted_port((0.049, REPLY_FRAME[:4]))
        session = F3Session(port, timeout_s=0.053, clock=port.monotonic)
        with self.assertRaises(TimeoutError):
            self.exchange(session)
        self.assertAlmostEqual(port.monotonic(), 0.053)
        self.assertFalse(port.is_open)
        self.assertEqual(requests, [REQUEST_FRAME])

    def test_matching_reply_at_or_after_deadline_is_rejected(self):
        for reply_time in (0.1, 0.11):
            with self.subTest(reply_time=reply_time):
                port, _ = scripted_port((reply_time, REPLY_FRAME))
                session = F3Session(port, timeout_s=0.1, clock=port.monotonic)
                with self.assertRaises(TimeoutError):
                    self.exchange(session)
                self.assertAlmostEqual(port.monotonic(), 0.1)
                self.assertFalse(port.is_open)

    def test_reconnect_discards_partial_state_and_sends_only_new_request(self):
        old_port, old_requests = scripted_port(
            (0, REPLY_FRAME[:4]), (0.02, None), (0.08, REPLY_FRAME[4:])
        )
        session = F3Session(old_port, clock=old_port.monotonic)
        with self.assertRaisesRegex(OSError, "peer detached"):
            self.exchange(session)
        self.assertFalse(old_port.is_open)
        self.assertAlmostEqual(old_port.monotonic(), 0.02)
        self.assertEqual(old_requests, [REQUEST_FRAME])

        fresh_request = b"\x42\x18"
        fresh_reply = fresh_request + b"new"
        fresh_port, fresh_requests = scripted_port((0.01, _encode(fresh_reply)))
        fresh_port.queue_rx(REPLY_FRAME[4:] + REPLY_FRAME)
        reconnected = F3Session(fresh_port, clock=fresh_port.monotonic)
        self.assertEqual(fresh_requests, [])
        self.assertEqual(self.exchange(reconnected, fresh_request), fresh_reply)
        self.assertEqual(fresh_requests, [_encode(fresh_request)])
        reconnected.close()
        self.assertFalse(fresh_port.is_open)

    def test_short_write_retires_session(self):
        port, _ = scripted_port()
        session = F3Session(port, clock=port.monotonic)
        with patch.object(port, "write", return_value=len(REQUEST_FRAME) - 1) as write:
            with self.assertRaisesRegex(OSError, "Incomplete F3 request write"):
                self.exchange(session)
            write.assert_called_once_with(REQUEST_FRAME)
        self.assertFalse(port.is_open)

    def test_overlapping_exchange_is_rejected_without_writing(self):
        requests = []

        def peer(data, port):
            with self.assertRaisesRegex(RuntimeError, "Another F3 exchange is active"):
                session.exchange(b"second", reply_prefix=b"second", max_reply_body_bytes=16)
            requests.append(data)
            port.queue_rx(REPLY_FRAME)

        port = VirtualSerial(peer)
        session = F3Session(port, clock=port.monotonic)
        self.assertEqual(self.exchange(session), REPLY)
        self.assertEqual(requests, [REQUEST_FRAME])
