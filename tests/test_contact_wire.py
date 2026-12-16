"""OPENMBOT_CONTACT_EVENT (id 42280): generated C header vs the Python dialect, host decoder, deduplication, lost events, reboot."""
import re
import xml.etree.ElementTree as ET
from pathlib import Path

import pytest

pytest.importorskip("pymavlink")
from openmbot import contact_wire, mavlink_openmbot as dialect  # noqa: E402
from openmbot.mavlink_robot import MavlinkRobot  # noqa: E402

ROOT = Path(__file__).resolve().parents[1]
ENC = dialect.MAVLink(None, 1, 1)


def frame(seq, time_us, **kw):
    f = dict(time_us=time_us, seq=seq, peak_decel=5.5, jerk=900.0, dv=0.21, confidence=0.8, sonar_range=1.2, speed=0.3, direction=1,
             sonar_state=3, flags=0)
    f.update(kw)
    return dialect.MAVLink_openmbot_contact_event_message(**f).pack(ENC)


@pytest.fixture
def robot():
    return MavlinkRobot(None, b"\0" * 32)


def feed(robot, *frames, now=102.0):
    for f in frames:
        robot._read_contact(f, now)


def test_id_is_free_and_the_header_is_generated_from_the_xml():
    nodes = ET.parse(ROOT / "firmware/core/mavlink/openmbot.xml").findall("./messages/message")
    ids = {m.attrib["name"]: int(m.attrib["id"]) for m in nodes}
    assert ids["OPENMBOT_CONTACT_EVENT"] == 42280 and len(set(ids.values())) == len(ids)
    header = (ROOT / "firmware/core/mavlink/mavlink_msg_openmbot_contact_event.h").read_text()
    assert "#define MAVLINK_MSG_ID_OPENMBOT_CONTACT_EVENT 42280" in header
    assert int(re.search(r"MAVLINK_MSG_ID_OPENMBOT_CONTACT_EVENT_LEN (\d+)", header).group(1)) == 39


def test_event_decodes_and_repeats_are_dropped(robot):
    feed(robot, frame(1, 5_000_000, flags=3, direction=2), frame(1, 5_000_000), frame(1, 5_000_000))
    events = robot.contact_events()
    assert len(events) == 1
    e = events[0]
    assert (e.seq, e.time_us, e.direction, e.sonar_state, e.clipped, e.after_lift) == (1, 5_000_000, "front_left", "far", True, True)
    assert abs(e.peak_decel - 5.5) < 1e-6 and e.missed_before == 0 and e.boot == 0
    assert robot.contact_events() == [] and robot.contact_latest.seq == 1
    feed(robot, frame(1, 5_000_000))                    # the 1 Hz repeat of an event already returned
    assert robot.contact_events() == []


def test_missed_events_and_reboot(robot):
    feed(robot, frame(1, 5_000_000), frame(4, 9_000_000), frame(5, 12_000_000))
    es = robot.contact_events()
    assert [(e.seq, e.missed_before) for e in es] == [(1, 0), (4, 2), (5, 0)]
    feed(robot, frame(1, 2_000_000), frame(1, 2_000_000), frame(2, 3_000_000))   # rebooted: seq and device time start over
    es = robot.contact_events()
    assert [(e.boot, e.seq, e.missed_before) for e in es] == [(1, 1, 0), (1, 2, 0)]
    assert robot.contact_latest.boot == 1


def test_clock_restart_marks_a_reboot_even_when_the_numbers_go_up(robot):
    feed(robot, frame(2, 5_000_000))
    with robot._state:
        robot._slam_epoch_reset()
    feed(robot, frame(3, 9_000_000))
    es = robot.contact_events()
    assert [(e.boot, e.seq) for e in es] == [(0, 2), (1, 3)]


def test_a_late_older_event_is_kept_once(robot):
    feed(robot, frame(5, 12_000_000), frame(4, 9_000_000), frame(4, 9_000_000))
    assert [e.seq for e in robot.contact_events()] == [5, 4]


def test_corrupt_and_foreign_packets_are_ignored(robot):
    bad = bytearray(frame(1, 5_000_000))
    bad[-3] ^= 0xFF
    feed(robot, bytes(bad), b"\x00\x01\x02")
    assert robot.contact_events() == []
