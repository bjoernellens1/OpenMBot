import struct
import unittest

from openmbot.connected import EVENT, EVENT_FIELDS, HEADER, STATE, STATE_FIELDS, Peer


def synchronize(a, b):
    probe = a.probe(10_000)
    reply, _, _ = b.receive(probe, 12_300)
    return a.receive(reply, 10_800)


class ConnectedTests(unittest.TestCase):
    def test_clock_interval_and_correlated_telemetry(self):
        a = Peer(iter((1, 3)).__next__)
        b = Peer(iter((2, 4)).__next__)
        self.assertEqual(synchronize(a, b)[2], "synchronized")
        lower, upper = a.offset_bounds(11_000)
        self.assertLessEqual(lower, 2000)
        self.assertGreaterEqual(upper, 2000)
        request = b.probe(13_000)
        reply, _, _ = a.receive(request, 11_300)
        self.assertEqual(b.receive(reply, 13_800)[2], "synchronized")

        state = struct.pack(STATE_FIELDS, 1, 1, 1, 1, 480, -5, 5, 1500, 0, 0, 0, 0, 0x55)
        encoded = b.outgoing(STATE, 15_000, state)
        self.assertLess(len(encoded), 250)
        _, update, decision = a.receive(encoded, 13_700)
        self.assertEqual(decision, "accepted")
        self.assertEqual(update[3][5], -5)
        self.assertLessEqual(update[4][0], 700)
        self.assertGreaterEqual(update[4][1], 700)
        self.assertEqual(a.receive(encoded, 14_000)[2], "repeated_or_reordered")
        self.assertEqual(a.receive(encoded + b"x", 14_000)[2], "malformed")
        a.probe(2_010_000)
        self.assertEqual(a.receive(encoded, 2_010_000)[2], "session")
        self.assertEqual(a.epoch, 3)

    def test_unsolicited_or_expired_reply_cannot_select_a_peer(self):
        a = Peer(lambda: 1)
        b = Peer(lambda: 2)
        request = a.probe(0)
        reply, _, _ = b.receive(request, 200)
        self.assertEqual(a.receive(reply, 300_000)[2], "clock")
        self.assertIsNone(a.offset_bounds(300_000))
        invalid = struct.pack(HEADER, 1, 255, 2, 1, 1, 500)
        self.assertEqual(a.receive(invalid, 300_000)[2], "malformed")
        self.assertIsNone(a.outgoing(EVENT, 300_000, struct.pack(EVENT_FIELDS, 0, 1)))

    def test_age_bounds_cover_samples_captured_before_the_latest_probe(self):
        state = struct.pack(STATE_FIELDS, 1, 1, 1, 1, 480, -5, 5, 1500, 0, 0, 0, 0, 0x55)
        for rate in (999_800, 1_000_200):
            with self.subTest(rate_ppm=rate):
                def remote(t):
                    return 1_000_000 + t * rate // 1_000_000

                local, peer = Peer(lambda: 1), Peer(lambda: 2)
                reply, _, _ = local.receive(peer.probe(remote(10_000)), 10_000)
                self.assertEqual(peer.receive(reply, remote(10_000))[2], "synchronized")
                stale = peer.outgoing(STATE, remote(750_000), state)
                fresh = peer.outgoing(STATE, remote(750_220), state)

                reply, _, _ = peer.receive(local.probe(1_000_000), remote(1_000_000))
                self.assertEqual(local.receive(reply, 1_000_000)[2], "synchronized")
                self.assertEqual(local.receive(stale, 1_000_020), (None, None, "stale"))
                _, observation, decision = local.receive(fresh, 1_000_020)
                self.assertEqual(decision, "accepted")
                lower, upper = observation[-1]
                self.assertLessEqual(lower, 249_800)
                self.assertGreaterEqual(upper, 249_800)
