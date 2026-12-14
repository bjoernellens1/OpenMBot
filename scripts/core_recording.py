"""Replay a Core flight recording without requiring a serial device."""

import argparse
import json
from pathlib import Path
import struct


_HEADER = struct.Struct("<8sQQQQQ")
_MAGIC = b"OMBR\x01\x00\x00\x00"
RECORD = struct.Struct("<QQ4I4i4HHHI")
_STATES = ("unavailable", "fresh", "stale", "no_echo")
_SENSORS = ("battery", "left_encoder", "right_encoder", "sonar")


def collect_pages(read_page, start, end, *, tail=False):
    """Return one contiguous export and account for an already retired prefix."""
    cursor = start
    kept = start
    result = bytearray()
    while cursor < end:
        limit = min(8, end - cursor)
        actual, values = read_page(cursor, limit, tail)
        count, partial = divmod(len(values), RECORD.size)
        if actual < cursor or partial or count > limit:
            raise ValueError("invalid Core recording page")
        if actual > cursor:
            if result:
                raise ValueError("the Core recording overtook the export")
            kept = cursor = actual
        if cursor >= end:
            return end, b""
        count = min(count, end - cursor)
        if not count:
            raise ValueError("Core recording ended before the export fence")
        result.extend(values[:count * RECORD.size])
        cursor += count
    return kept, bytes(result)


def encode_archive(record_start, records, tail_start, tail, gaps):
    return (_HEADER.pack(_MAGIC, record_start, len(records) // RECORD.size,
                         tail_start, len(tail) // RECORD.size, gaps) + records + tail)


def _validate_records(records):
    previous_us = previous_slot = None
    gaps = 0
    for row in records:
        time_us, slot = row[:2]
        if previous_us is not None:
            if time_us <= previous_us or slot <= previous_slot:
                raise ValueError("Core recording time and slots must increase")
            gaps += slot - previous_slot - 1
        previous_us, previous_slot = time_us, slot
    return gaps


def _event(record, kind):
    time_us, slot, *data = record
    status, faults, link_drops = data[-3:]
    sensors = {
        name: {
            "sequence": data[i], "wire_value": data[4 + i],
            "age_ms": None if data[8 + i] == 65535 else data[8 + i],
            "validity": _STATES[(status >> (2 * i)) & 3],
        }
        for i, name in enumerate(_SENSORS)
    }
    return {"type": kind, "time_us": time_us, "slot": slot, "sensors": sensors,
            "faults": faults, "link_rx_drops": link_drops}


def replay(archive, *, emit=None):
    if len(archive) < _HEADER.size:
        raise ValueError("truncated Core recording header")
    magic, first, count, fault_start, fault_count, cumulative_gaps = _HEADER.unpack_from(archive)
    if magic != _MAGIC or count > 4096 or fault_count > 32:
        raise ValueError("unsupported Core recording header")
    split = _HEADER.size + count * RECORD.size
    if len(archive) != split + fault_count * RECORD.size:
        raise ValueError("Core recording length differs from its header")
    records = list(RECORD.iter_unpack(archive[_HEADER.size:split]))
    tail = list(RECORD.iter_unpack(archive[split:]))
    gaps = _validate_records(records)
    _validate_records(tail)
    if gaps > cumulative_gaps or any(not record[-2] for record in tail):
        raise ValueError("invalid Core recording gap counter or fault tail")
    sensor_states = {name: dict.fromkeys(_STATES, 0) for name in _SENSORS}
    for record in records:
        flags = record[-3]
        for i, name in enumerate(_SENSORS):
            sensor_states[name][_STATES[(flags >> (2 * i)) & 3]] += 1
        if emit is not None:
            emit(_event(record, "sample"))
    if emit is not None:
        for record in tail:
            emit(_event(record, "fault"))
    return {
        "first_cursor": first, "records": count,
        "first_fault_cursor": fault_start, "fault_records": fault_count,
        "gap_slots_in_records": gaps, "gap_slots_at_export": cumulative_gaps,
        "span_us": records[-1][0] - records[0][0] if count else 0,
        "sensor_state_counts": sensor_states,
        "fault_mask": _fault_mask(tail),
        "last_record": records[-1] if count else None,
    }


def _fault_mask(tail):
    combined = 0
    for record in tail:
        combined |= record[-2]
    return combined


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("archive", type=Path)
    parser.add_argument("--jsonl", action="store_true", help="emit individual sample and fault records as JSON lines")
    args = parser.parse_args()
    with args.archive.open("rb") as source:
        data = source.read(_HEADER.size + (4096 + 32) * RECORD.size + 1)

    def emit(event):
        print(json.dumps(event))

    try:
        summary = replay(data, emit=emit if args.jsonl else None)
        if args.jsonl:
            emit({"type": "summary", **summary})
        else:
            print(json.dumps(summary, indent=2))
    except ValueError as error:
        parser.exit(1, f"Core recording replay failed: {error}\n")


if __name__ == "__main__":
    main()
