import unittest

from scripts.core_recording import RECORD, collect_pages, encode_archive, replay
from scripts.qemu_core_recording import _retained_fault_overlap


def record(slot, *, faults=0):
    status = 1 | (2 << 2) | (3 << 6)
    return RECORD.pack(slot * 20_000, slot, 7, 8, 0, 9, 48, -12, 0, 1500,
                       49, 25, 65535, 18, status, faults, 0)


class CoreRecordingTests(unittest.TestCase):
    def test_replays_signed_values_and_missing_slots_with_a_fault_tail(self):
        data = record(5) + record(6) + record(9, faults=16)
        history = encode_archive(4, data, 3, record(9, faults=16), 2)
        events = []
        result = replay(history, emit=events.append)
        self.assertEqual(result["first_cursor"], 4)
        self.assertEqual(result["gap_slots_in_records"], 2)
        self.assertEqual(result["fault_mask"], 16)
        self.assertEqual(result["sensor_state_counts"]["sonar"]["no_echo"], 3)
        self.assertEqual(result["sensor_state_counts"]["left_encoder"]["stale"], 3)
        self.assertEqual(result["last_record"][7], -12)
        self.assertEqual([event["type"] for event in events], ["sample", "sample", "sample", "fault"])
        self.assertEqual(events[0]["sensors"]["left_encoder"]["wire_value"], -12)
        self.assertIsNone(events[0]["sensors"]["right_encoder"]["age_ms"])
        with self.assertRaisesRegex(ValueError, "length"):
            replay(history[:-1])
        with self.assertRaisesRegex(ValueError, "increase"):
            replay(encode_archive(0, record(5) * 2, 0, b"", 0))
        with self.assertRaisesRegex(ValueError, "fault tail"):
            replay(encode_archive(4, data, 3, record(9), 2))

    def test_collect_reports_a_retired_prefix_and_clips_at_the_export_fence(self):
        def page(cursor, count, tail):
            cursor = max(6, cursor)
            return cursor, b"".join(record(slot) for slot in range(cursor, cursor + count))

        first, data = collect_pages(page, 5, 23)
        self.assertEqual(first, 6)
        self.assertEqual([row[1] for row in RECORD.iter_unpack(data)], list(range(6, 23)))

    def test_export_fails_when_a_reader_is_overtaken_between_pages(self):
        def page(cursor, count, tail):
            cursor += 2 if cursor else 0
            return cursor, record(cursor) * count

        with self.assertRaisesRegex(ValueError, "overtook"):
            collect_pages(page, 0, 12)

    def test_snapshot_matches_retained_faults_after_older_faults_retire(self):
        ring = encode_archive(0, b"", 10, record(10, faults=8) + record(11, faults=16), 0)
        snapshot = encode_archive(0, b"", 11, record(11, faults=16) + record(12, faults=16), 0)
        self.assertEqual(_retained_fault_overlap(ring, replay(ring), snapshot, replay(snapshot)), 1)

        later = encode_archive(0, b"", 12, record(12, faults=16) + record(13, faults=16), 0)
        self.assertEqual(_retained_fault_overlap(ring, replay(ring), later, replay(later)), 0)

        changed = encode_archive(0, b"", 11, record(11, faults=32) + record(12, faults=16), 0)
        with self.assertRaisesRegex(RuntimeError, "changed faults"):
            _retained_fault_overlap(ring, replay(ring), changed, replay(changed))
