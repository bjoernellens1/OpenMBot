from collections import deque
import errno
import hmac
import sys
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

from openmbot.connected import STATE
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
        radio.stats.return_value = (0, 0, 0, 0, 0)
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

    @patch("os.urandom", side_effect=[i.to_bytes(8, "little") for i in range(1, 8)])
    def test_paired_diagnostics_distinguish_delivery_replay_and_disconnect(self, _random):
        addresses = (b"\x02peer0", b"\x02peer1")
        delivered = True
        now = 10000
        flags = 0
        incoming = {address: deque() for address in addresses}
        signer = lambda key, data: hmac.digest(key, data, "sha256")

        class Radio:
            def __init__(self, address):
                self.address = address
                self.enabled = False
                self.tx = self.failures = self.rx = 0
                self.last_state = None

            def active(self, enabled=None):
                if enabled is not None:
                    self.enabled = enabled
                return self.enabled

            def set_pmk(self, _):
                pass

            def add_peer(self, address, **settings):
                self.peer = address
                self.settings = settings

            def peer_count(self):
                return (1, int(self.settings["encrypt"]))

            def stats(self):
                return self.tx, self.tx, self.failures, self.rx, 0

            def irecv(self, _):
                queue = incoming[self.address]
                if not queue:
                    return None, None
                self.rx += 1
                return queue.popleft()

            def send(self, peer, packet, _):
                self.tx += 1
                if delivered:
                    incoming[peer].append((self.address, packet))
                    if packet[1] == STATE:
                        self.last_state = packet
                else:
                    self.failures += 1
                return True

        def connect(index):
            clock = lambda: now + index * 2000
            core = SimpleNamespace(monotonic_us=clock, radio_mac=signer,
                                   radio_verify=lambda key, data: hmac.compare_digest(signer(key, data[:-16])[:16], data[-16:]),
                                   radio_state=lambda: (clock(), (1,) * 4, (0,) * 4, (0,) * 4, flags))
            station = SimpleNamespace(active=lambda: True, config=lambda _: CHANNEL)
            modules = {"espnow": SimpleNamespace(ESPNow=lambda: radios[index]), "native_core": core,
                       "network": SimpleNamespace(WLAN=SimpleNamespace(IF_STA=0))}
            with patch.dict(sys.modules, modules):
                return Connected(station, addresses[1 - index], bytes(range(1, 17)), bytes(range(17, 33)), rate=50)

        radios = [Radio(address) for address in addresses]
        left, right = connect(0), connect(1)
        try:
            def step_for(milliseconds):
                nonlocal now
                for _ in range(milliseconds // 2):
                    left.step()
                    right.step()
                    now += 2000

            step_for(620)
            flags = 0x55
            step_for(40)
            health = right.health()
            self.assertLessEqual(health["clock_offset_us"][0], -2000)
            self.assertGreaterEqual(health["clock_offset_us"][1], -2000)
            self.assertGreater(health["accepted_packets"]["state"], 10)
            self.assertEqual(health["accepted_packets"]["event"], 1)
            self.assertGreater(health["queued_packets"]["state"], 10)

            retired = radios[0].last_state
            incoming[addresses[1]].extend(((addresses[0], retired), (addresses[0], b"bad tag"),
                                          (b"\x02other", retired)))
            step_for(6)
            health = right.health()
            self.assertEqual(health["receive_decisions"]["repeated_or_reordered"], 1)
            self.assertEqual(health["rejected_tags"], 1)
            self.assertEqual(health["foreign_packets"], 1)

            delivered = False
            now += 2100000
            # Observing an expired proof does not run the session state machine.
            self.assertIsNone(right.health()["clock_offset_us"])
            self.assertEqual(right.health()["expired_clock_proofs"], 0)
            step_for(600)
            outage = right.health()
            self.assertIsNone(outage["clock_offset_us"])
            self.assertEqual(outage["expired_clock_proofs"], 1)
            self.assertGreater(outage["driver"]["tx_failures"], 0)
            self.assertEqual(outage["queue_failures"], 0)

            delivered = True
            step_for(650)
            incoming[addresses[1]].append((addresses[0], retired))
            step_for(8)
            resumed = right.health()
            self.assertIsNotNone(resumed["clock_offset_us"])
            self.assertGreater(resumed["receive_decisions"]["session"], outage["receive_decisions"].get("session", 0))
            self.assertGreater(resumed["accepted_packets"]["state"], outage["accepted_packets"]["state"])
        finally:
            left.close()
            right.close()
        self.assertFalse(right.health()["radio_active"])
