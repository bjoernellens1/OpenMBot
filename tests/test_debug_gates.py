"""Static guards and surface tests for debug mode (firmware/core/debug_gates.c, docs/DEBUG.md,
scripts/debug_session.py)."""
import json
import pathlib
import re
import subprocess
import sys

ROOT = pathlib.Path(__file__).resolve().parents[1]
CORE = ROOT / "firmware/core"
sys.path.insert(0, str(ROOT))

from scripts import debug_session  # noqa: E402


def _strip(text):
    text = re.sub(r"/\*.*?\*/", "", text, flags=re.S)
    return re.sub(r"//[^\n]*", "", text)


def _src(name):
    return _strip((CORE / name).read_text())


def _function(text, signature):
    start = text.index(signature)
    brace = text.index("{", start)
    depth, i = 1, brace + 1
    while depth:
        depth += {"{": 1, "}": -1}.get(text[i], 0)
        i += 1
    return text[brace:i]


def _gate_names():
    return re.findall(r'\{"(\w+)", DEBUG_GATE_\w+\}', _src("debug_gates.c"))


def test_every_activity_checks_its_gate():
    acquire = _function(_src("native_core.c"), "static void acquire(void *arg)")
    for bit in ("MOTOR_FRAMES", "MODULE_LIGHTS", "ULTRASONIC", "QUAD_COLOR", "MBUILD_ENUM", "ENCODERS", "BATTERY"):
        assert "DEBUG_GATE_" + bit in acquire, bit
    assert "DEBUG_GATE_ESTIMATION" in _function(_src("estimation.c"), "static void estimate(void *arg)")
    assert "DEBUG_GATE_RECORDER" in _function(_src("recording.c"), "static void record_task(void *arg)")
    assert "DEBUG_GATE_MAVLINK" in _function(_src("native_mavlink.c"), "static void serve(void *arg)")
    assert "DEBUG_GATE_IMU" in _src("native_core.c") and "openmbot_imu_hold" in _src("native_core.c")
    assert 'get("display"' in (CORE / "status_display.py").read_text()
    assert '_gate_open("eyes")' in (CORE / "lights.py").read_text()


def test_gate_check_is_one_atomic_load():
    header = _src("debug_gates.h")
    body = _function(header, "static inline bool debug_gate_open(uint32_t bit)")
    assert body.count("atomic_load") == 1 and "lock" not in body.lower()


def test_stop_frames_and_watchdogs_are_not_gated():
    acquire = _function(_src("native_core.c"), "static void acquire(void *arg)")
    stop_branch = acquire[acquire.index("SHIELD_MOTOR_SEND_STOP"):]
    stop_branch = stop_branch[:stop_branch.index("#endif")]
    assert "debug_gate" not in stop_branch
    # only the speed request is gated; the stop flag comes straight from motion
    assert "request = request && debug_gate_open(DEBUG_GATE_MOTOR_FRAMES)" in acquire
    assert "stop = " not in acquire.split("DEBUG_GATE_MOTOR_FRAMES")[1].split("shield_motor_decide")[0]
    motion = _src("motion.c")
    assert "debug_gate" not in motion.replace("debug_arm_allowed", "").replace("debug_gates.h", "")  # control loop and watchdog untouched
    for name in ("native_link.c", "native_link_tcp.c", "native_ota.c"):
        assert "debug_gate" not in _src(name), name
    heartbeat = _function(_src("native_mavlink.c"), "static void serve(void *arg)")
    assert heartbeat.index("send_heartbeat") < heartbeat.index("DEBUG_GATE_MAVLINK")


def test_arming_is_refused_in_debug_mode_without_encoders_and_motor():
    arm = _function(_src("motion.c"), "bool openmbot_motion_arm(motion_owner_t owner)")
    assert "debug_arm_allowed()" in arm
    header = _src("debug_gates.h")
    assert "DEBUG_GATE_ARM_REQUIRED (DEBUG_GATE_ENCODERS | DEBUG_GATE_MOTOR_FRAMES)" in header
    assert _gate_names().count("encoders") == 1
    core = _src("native_core.c")
    # entering debug mode and closing a required gate disarm first
    assert core.count("debug_stop_motion()") >= 2


def test_default_is_all_gates_open_and_nothing_persists():
    source = _src("debug_gates.c")
    assert "openmbot_debug_open = DEBUG_GATE_ALL" in source
    assert "openmbot_debug_active = false" in source
    assert not re.search(r"nvs|spiffs|fopen|littlefs", source + _src("debug_gates.h"), re.I)


def test_surface_and_registration():
    core = _src("native_core.c")
    for name in ("debug_mode", "debug_gate", "debug_gates"):
        assert "MP_QSTR_%s)" % name in core
    assert "MP_QSTR_gated" in core
    assert "debug_gates.c" in (CORE / "micropython.cmake").read_text()
    assert _gate_names() == list(debug_session.GATES)


def test_gate_bits_are_unique_and_cover_all():
    header = (CORE / "debug_gates.h").read_text()
    shifts = [int(n) for n in re.findall(r"#define DEBUG_GATE_(?!ALL|ARM)\w+ \(1u << (\d+)\)", header)]
    assert shifts == list(range(len(shifts)))
    assert "DEBUG_GATE_ALL ((1u << %d) - 1u)" % len(shifts) in header


def test_debug_session_plan_and_table():
    assert [label for label, _ in debug_session.plan()] == list(debug_session.GATES)
    assert debug_session.plan(only="IMU") == [("imu", ["imu"])]
    assert debug_session.plan(combine="encoders,battery") == [("encoders+battery", ["encoders", "battery"])]
    for bad in ({"only": "nope"}, {"combine": "encoders,nope"}):
        try:
            debug_session.plan(**bad)
        except ValueError:
            pass
        else:
            raise AssertionError(bad)
    snippet = debug_session.build_snippet(debug_session.plan(only="encoders"), 2)
    compile(snippet, "snippet", "exec")
    out = "RESULT " + json.dumps({"label": "encoders", "bus": {k: 1 for k in debug_session.BUS_KEYS},
                                   "rows": {"encoders": {"rate_hz": 50.0, "errors": 0}}}) + "\nDONE\n"
    table = debug_session.format_table(debug_session.parse(out))
    assert "encoders" in table and "50.0/0" in table


def test_debug_session_runs_on_host_with_fake_core():
    snippet = debug_session.build_snippet(debug_session.plan(only="battery"), 0)
    fake = '''
import sys, types
state = {"on": False, "open": {}}
core = types.ModuleType("native_core")
names = %s
def debug_mode(on=None):
    if on is not None:
        state["on"] = on
    return state["on"]
def debug_gate(name, on=None):
    if on is not None:
        state["open"][name] = on
    return state["open"].get(name, True)
def debug_gates():
    return {n: state["open"].get(n, True) for n in names}
def drivers():
    row = {"rate_hz": 1.0, "errors": 0}
    bus = {"tx_bps": 1, "rx_bps": 2, "misses": 0, "late": 0, "malformed": 0,
           "sonar_max_latency_us": 0, "encoder_max_latency_us": 0}
    return dict({n: row for n in %s}, bus=bus)
core.debug_mode, core.debug_gate, core.debug_gates, core.drivers = debug_mode, debug_gate, debug_gates, drivers
sys.modules["native_core"] = core
''' % (json.dumps(list(debug_session.GATES)), json.dumps(["encoders", "battery", "ultrasonic", "quad_color",
                                                          "shield_motor", "imu", "lcd_pins", "leds"]))
    result = subprocess.run([sys.executable, "-c", fake + snippet], capture_output=True, text=True, timeout=30)
    assert result.returncode == 0, result.stderr
    rows = debug_session.parse(result.stdout)
    assert [row["label"] for row in rows] == ["(none)", "battery"]
    assert "DONE" in result.stdout
