import errno
import hmac
import sys
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

from openmbot.connected_board import CHANNEL, Connected, TlsMirror


class MirrorTests(unittest.TestCase):
    def test_completes_partial_frame_and_drops_a_queued_packet(self):
        class ShortWriter:
            def __init__(self):
                self.results = iter((1, OSError(errno.EAGAIN), 8))
                self.data = bytearray()

            def write(self, data):
                value = next(self.results)
                if isinstance(value, OSError):
                    raise value
                sent = min(len(data), value)
                self.data.extend(data[:sent])
                return sent

        stream = ShortWriter()
        mirror = TlsMirror(stream)
        mirror.offer(b"first")
        mirror.pump()
        mirror.offer(b"second")
        mirror.pump()
        self.assertEqual(stream.data, b"\x05\0first")
        self.assertEqual(mirror.dropped, 1)


class RadioTests(unittest.TestCase):
    def test_only_the_encrypted_peer_is_configured_and_probes_are_tagged(self):
        interface = Mock()
        interface.active.return_value = True
        interface.config.return_value = CHANNEL
        radio = Mock()
        radio.active.return_value = False
        radio.peer_count.return_value = (1, 1)
        radio.send.return_value = True
        address = bytes.fromhex("02123456789a")
        pmk, lmk = bytes(range(16)), bytes(range(16, 32))
        signer = lambda key, data: hmac.digest(key, data, "sha256")
        radio.irecv.side_effect = ((address, b"unauthenticated"), (None, None))
        core = SimpleNamespace(monotonic_us=lambda: 0,
                               radio_state=lambda: (0, (0,) * 4, (0,) * 4, (65535,) * 4, 0),
                               radio_mac=signer, radio_verify=lambda key, data: False)
        modules = {
            "espnow": SimpleNamespace(ESPNow=lambda: radio),
            "native_core": core,
            "network": SimpleNamespace(WLAN=SimpleNamespace(IF_STA=0)),
        }
        with patch.dict(sys.modules, modules):
            node = Connected(interface, address, pmk, lmk)
            node.step()
            node.close()
        radio.set_pmk.assert_called_once_with(pmk)
        radio.add_peer.assert_called_once_with(address, lmk=lmk, channel=CHANNEL, ifidx=0, encrypt=True)
        radio.active.assert_called_with(False)
        self.assertEqual(node.rejected_packets, 1)
        radio.send.assert_called_once()
        target, packet, blocking = radio.send.call_args.args
        self.assertEqual(target, address)
        self.assertFalse(blocking)
        message_key = signer(lmk, b"OpenMBot C7 message authentication v1")
        self.assertEqual(packet[-16:], signer(message_key, packet[:-16])[:16])
