"""Static guard for MAVLink stage M1 (firmware/core/native_mavlink.c, docs/MAVLINK.md)."""
import pathlib
import re

ROOT = pathlib.Path(__file__).resolve().parents[1]
SOURCE = ROOT / "firmware/core/native_mavlink.c"
COMMON = ROOT / "firmware/core/third_party/mavlink/common"
MESSAGES = {
    "HEARTBEAT": 0,
    "SYS_STATUS": 1,
    "BATTERY_STATUS": 147,
    "DISTANCE_SENSOR": 132,
    "TIMESYNC": 111,
    "WHEEL_DISTANCE": 9000,
}


def _text():
    text = SOURCE.read_text()
    text = re.sub(r"/\*.*?\*/", "", text, flags=re.S)
    return re.sub(r"//[^\n]*", "", text)


def _define(name):
    path = next(d / f"mavlink_msg_{name.lower()}.h" for d in (COMMON, COMMON.parent / "minimal")
                if (d / f"mavlink_msg_{name.lower()}.h").exists())
    return int(re.search(rf"#define MAVLINK_MSG_ID_{name}\s+(\d+)", path.read_text()).group(1))


def test_headers_carry_the_message_ids():
    for name, expected in MESSAGES.items():
        assert _define(name) == expected, name


def test_framing_uses_generated_pack_helpers():
    text = _text()
    for name in MESSAGES:
        if name != "TIMESYNC":
            assert f"mavlink_msg_{name.lower()}_pack(" in text, name
    assert "mavlink_msg_timesync_pack(" in text
    assert "mavlink_parse_char(" in text and "mavlink_msg_to_send_buffer(" in text
    assert not re.search(r"0xFD\b|0xfd\b", text)  # no hand-rolled MAVLink 2 magic byte


def test_task_loop_does_not_allocate_or_print():
    text = _text()
    assert not re.search(r"\b(malloc|calloc|realloc|free|printf|ESP_LOG\w|mp_printf|m_new\w*)\s*\(", text)
    assert "xTaskCreateStaticPinnedToCore(" in text


def test_priority_below_control_and_locks_not_held_over_sockets():
    text = _text()
    mavlink = int(re.search(r"MAV_PRIORITY\s*=\s*(\d+)", text).group(1))
    motion = (ROOT / "firmware/core/motion.c").read_text()
    control = int(re.search(r'"core_control",[^;]*?NULL,\s*(\d+)', motion, re.S).group(1))
    assert mavlink < control
    assert re.search(r"STACK_BYTES\s*=\s*(\d+)", text) and int(re.search(r"STACK_BYTES\s*=\s*(\d+)", text).group(1)) <= 6144  # M3 grew it from 4096 for the signature check
    assert not re.search(r"xSemaphoreTake|portENTER_CRITICAL|taskENTER_CRITICAL", text)


def test_destination_and_ids():
    text = _text()
    assert "INADDR_BROADCAST" in text and "peer = from" in text
    assert "SYSTEM_ID = 1" in text and "MAV_COMP_ID_AUTOPILOT1" in text
    assert "MAV_TYPE_GROUND_ROVER" in text and "MAV_AUTOPILOT_GENERIC" in text


def test_docs_and_health_keys():
    doc = (ROOT / "docs/MAVLINK.md").read_text()
    core = (ROOT / "firmware/core/native_core.c").read_text()
    for key in ("mavlink_tx", "mavlink_rx", "mavlink_peer", "mavlink_stack_free"):
        assert key in core and key in doc
    assert "14550" in doc and "scripts/mavlink_monitor.py" in doc
