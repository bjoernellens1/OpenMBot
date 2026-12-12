"""Synthetic Live Mode protocol fixtures. No frames were captured from hardware."""

import unittest

from openmbot.f3 import F3Session, _encode
from openmbot.stock import open_live_session, read_firmware_version
from openmbot.virtual_serial import VirtualSerial


_REQUEST = bytes.fromhex(
    "f3172400280134121e00637962657270692e6765745f6669726d776172655f76657273696f6e28295bf4"
)
_ONLINE = bytes.fromhex("f3f603000d00010ef4")
_READY_REQUEST = bytes.fromhex("f3fa0700280101000100315cf4")


class LiveSessionTests(unittest.TestCase):
    def test_sends_online_before_readiness_and_accepts_fresh_probe(self):
        requests = []

        def peer(request, port):
            requests.append(request)
            if request == _READY_REQUEST:
                port.queue_rx(_encode(b"\x28\x00\x02\x00\x00\x00{'ret': 0}"))
                port.queue_rx(_encode(b"\x28\x00\x01\x00\x00\x00{'ret': 1}"), delay_s=0.01)
            elif request == _REQUEST:
                port.queue_rx(_encode(b"\x28\x00\x34\x12\x00\x00{'ret': '44.01.013'}"))

        port = VirtualSerial(peer)
        session = open_live_session(port, request_id=1, clock=port.monotonic)
        self.assertEqual(read_firmware_version(session, request_id=0x1234), "44.01.013")
        self.assertEqual(requests, [_ONLINE, _READY_REQUEST, _REQUEST])

    def test_timeout_closes_port_without_resending_startup(self):
        requests = []
        port = VirtualSerial(lambda request, _: requests.append(request))
        with self.assertRaises(TimeoutError):
            open_live_session(port, request_id=1, timeout_s=0.1, clock=port.monotonic)
        self.assertFalse(port.is_open)
        self.assertEqual(requests, [_ONLINE, _READY_REQUEST])

    def test_invalid_readiness_retires_session(self):
        def peer(request, port):
            if request == _READY_REQUEST:
                port.queue_rx(_encode(b"\x28\x01\x01\x00\x00\x00{'ret': True}"))

        port = VirtualSerial(peer)
        with self.assertRaisesRegex(ValueError, "unexpected value"):
            open_live_session(port, request_id=1, clock=port.monotonic)
        self.assertFalse(port.is_open)

    def test_invalid_request_id_writes_nothing(self):
        requests = []
        port = VirtualSerial(lambda request, _: requests.append(request))
        with self.assertRaises(ValueError):
            open_live_session(port, request_id=True, clock=port.monotonic)
        self.assertEqual(requests, [])


class FirmwareVersionTests(unittest.TestCase):
    def session_with_replies(self, *replies):
        self.requests = []

        def peer(request, port):
            self.requests.append(request)
            for index, fragment in enumerate(replies):
                port.queue_rx(fragment, delay_s=index * 0.01)

        self.port = VirtualSerial(peer)
        return F3Session(self.port, clock=self.port.monotonic)

    def test_matches_fresh_script_index_with_different_reply_mode(self):
        stale = _encode(b"\x28\x01\x33\x12\x00\x00{'ret': '44.01.011'}")
        unrelated = _encode(b"\x29\x00\x34\x12\x00\x00{'ret': '44.01.012'}")
        fresh = _encode(b"\x28\x00\x34\x12\x00\x00{'ret': '44.01.013'}")
        session = self.session_with_replies(stale, unrelated, fresh[:8], fresh[8:])
        self.assertEqual(read_firmware_version(session, request_id=0x1234), "44.01.013")
        self.assertEqual(self.requests, [_REQUEST])

    def test_rejects_malformed_and_non_version_results(self):
        for result in (b"", b"\xff", b"dict(ret='44.01.013')", b"{'ret': 44}", b"{'err': 'unavailable'}"):
            with self.subTest(result=result):
                reply = _encode(b"\x28\x00\x34\x12\x00\x00" + result)
                session = self.session_with_replies(reply)
                with self.assertRaises(ValueError):
                    read_firmware_version(session, request_id=0x1234)

    def test_retires_session_on_oversized_reply(self):
        reply = _encode(b"\x28\x00\x34\x12\x00\x00" + b"x" * 123)
        session = self.session_with_replies(reply)
        with self.assertRaisesRegex(ValueError, "limit is 128"):
            read_firmware_version(session, request_id=0x1234)
        self.assertFalse(self.port.is_open)
        self.assertEqual(self.requests, [_REQUEST])

    def test_rejects_invalid_request_ids_before_sending(self):
        session = self.session_with_replies()
        for invalid in (-1, 0x10000, True, 1.0, "1"):
            with self.subTest(request_id=invalid), self.assertRaises(ValueError):
                read_firmware_version(session, request_id=invalid)
        self.assertEqual(self.requests, [])
