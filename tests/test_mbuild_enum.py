"""Reference model of the assign_id reply parser in firmware/core/drivers/mbuild.c.

The C logic (mbuild_parse_assign_reply + the frame scan inside mbuild_enumerate)
cannot be compiled for the host, so this test keeps a Python mirror of it and runs
it against the burst measured on the robot with native_core.mbuild_probe. The C and
this file must be changed together; docs/LED.md ("Module lights") holds the capture.
"""
import unittest


def _checksum(body):
    return sum(body) & 0x7F


def parse_assign_reply(frame):
    """Mirror of mbuild_parse_assign_reply (firmware/core/drivers/mbuild.c).

    A whole assign_id reply is F0 BLOCK 10 TYPE_HI TYPE_LO CS F7 (7 bytes, all body
    bytes 7-bit). Returns (type, block) or None.
    """
    if (len(frame) != 7 or frame[0] != 0xF0 or frame[6] != 0xF7 or frame[2] != 0x10
            or frame[1] == 0 or frame[1] >= 0x80
            or frame[3] >= 0x80 or frame[4] >= 0x80
            or frame[5] != _checksum(frame[1:5])):
        return None
    return ((frame[3] << 8) | frame[4], frame[1])


def parse_assign_burst(buf, capacity=8):
    """Mirror of the burst scan inside mbuild_enumerate (firmware/core/drivers/mbuild.c).

    Scans captured bytes for whole F0..F7 frames and returns the parsed entries as
    a {type: block} table (at most capacity entries, first wins per type).
    """
    table = {}
    found = 0
    i = 0
    while i + 6 < len(buf):
        if buf[i] != 0xF0:
            i += 1
            continue
        j = i + 1
        while j < len(buf) and buf[j] != 0xF0 and buf[j] != 0xF7 and buf[j] < 0x80:
            j += 1
        if j < len(buf) and buf[j] == 0xF7 and j - i - 1 == 5 and found < capacity:
            entry = parse_assign_reply(buf[i:j + 1])
            if entry is not None:
                table.setdefault(entry[0], entry[1])
                found += 1
        i = j + 1
    return table


# Measured on the robot: assign_id(2) to block 0 (`f0 00 10 02 12 f7`) made the
# chain answer in one burst: a universal response plus one assign_id reply per
# module (block 3 = 0x630F ultrasonic, block 4 = 0x6320 quad colour sensor).
ASSIGN_BURST = bytes.fromhex(
    "f0 00 15 12 27"  # universal response (block 0, command 0x15)
    " f7"
    "f0 03 10 63 0f 05"
    " f7"
    "f0 04 10 63 20 17"
    " f7"
)


class AssignBurstTests(unittest.TestCase):
    def test_measured_burst_parses_to_expected_table(self):
        self.assertEqual(parse_assign_burst(ASSIGN_BURST), {0x630F: 3, 0x6320: 4})

    def test_measured_reply_checksums(self):
        # The captured frames are consistent with the C checksum rule.
        self.assertEqual(_checksum(bytes.fromhex("03 10 63 0f")), 0x05)
        self.assertEqual(_checksum(bytes.fromhex("04 10 63 20")), 0x17)
        self.assertEqual(_checksum(bytes.fromhex("00 15 12")), 0x27)

    def test_corrupt_checksum_is_rejected(self):
        burst = bytearray(ASSIGN_BURST)
        burst[11] ^= 0x01  # checksum of the ultrasonic reply
        self.assertEqual(parse_assign_burst(bytes(burst)), {0x6320: 4})

    def test_universal_response_and_garbage_are_ignored(self):
        self.assertEqual(parse_assign_burst(bytes.fromhex("f0 00 15 12 27 f7")), {})
        self.assertEqual(parse_assign_burst(b"\x01\x02\xff" + ASSIGN_BURST),
                         {0x630F: 3, 0x6320: 4})

    def test_partial_frame_at_end_is_ignored(self):
        self.assertEqual(parse_assign_burst(ASSIGN_BURST + bytes.fromhex("f0 03 10 63")),
                         {0x630F: 3, 0x6320: 4})

    def test_capacity_caps_the_table(self):
        def reply(block, type_hi, type_lo):
            body = bytes([block, 0x10, type_hi, type_lo])
            return bytes([0xF0]) + body + bytes([_checksum(body), 0xF7])

        burst = b"".join(reply(2 + i, 0x63, 0x10 + i) for i in range(10))
        self.assertEqual(parse_assign_burst(burst, capacity=8),
                         {0x6300 + 0x10 + i: 2 + i for i in range(8)})
        self.assertEqual(len(parse_assign_burst(burst, capacity=3)), 3)


class IdentificationFrameTests(unittest.TestCase):
    """Checksum rule used for the boot-time identification requests (mbuild.c)."""

    def test_get_centimeter_frame_matches_the_measured_capture(self):
        block, body = 3, bytes.fromhex("63 0f 01")
        frame = bytes([0xF0, block]) + body + bytes([_checksum(bytes([block]) + body), 0xF7])
        self.assertEqual(frame, bytes.fromhex("f0 03 63 0f 01 76 f7"))

    def test_get_state_frame_checksum_follows_the_same_rule(self):
        block, body = 4, bytes.fromhex("63 20 04")
        checksum = _checksum(bytes([block]) + body)
        self.assertEqual(checksum, 0x0B)


if __name__ == "__main__":
    unittest.main()