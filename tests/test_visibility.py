"""Boot and error visibility (docs/STATUS.md "Visibility"): the event ring, visibility.py, the boot list and footer on
the screen, the synchronous boot POST with its stages, no silent failures in main_wifi.py, robot_log.py."""
import ast
import ctypes
import importlib.util
import shutil
import subprocess
import sys
import types
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parent.parent
CORE = ROOT / "firmware/core"
sys.path[:0] = [str(ROOT / "scripts"), str(ROOT)]
cc = shutil.which("cc") or shutil.which("gcc")


def load(name, path):
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


@pytest.fixture()
def vis(monkeypatch):
    monkeypatch.delitem(sys.modules, "native_core", raising=False)
    module = load("visibility", CORE / "visibility.py")
    monkeypatch.setitem(sys.modules, "visibility", module)
    return module


# ------------------------------------------------------------ the C ring (event_ring.c, host compiled)

class Entry(ctypes.Structure):
    _fields_ = [("ms", ctypes.c_uint32), ("severity", ctypes.c_uint8), ("text", ctypes.c_char * 51)]


class Ring(ctypes.Structure):
    _fields_ = [("entry", Entry * 16), ("posted", ctypes.c_uint32)]


@pytest.fixture(scope="module")
def lib(tmp_path_factory):
    if cc is None:
        pytest.skip("no host C compiler")
    out = tmp_path_factory.mktemp("ev") / "ev.so"
    subprocess.run([cc, "-O1", "-std=gnu11", "-Wall", "-Wextra", "-shared", "-fPIC", "-I", str(CORE), "-o", str(out),
                    str(CORE / "event_ring.c")], check=True)
    dll = ctypes.CDLL(str(out))
    dll.ev_post.argtypes = [ctypes.POINTER(Ring), ctypes.c_uint32, ctypes.c_uint8, ctypes.c_char_p]
    dll.ev_oldest.argtypes = [ctypes.POINTER(Ring)]
    dll.ev_get.argtypes = [ctypes.POINTER(Ring), ctypes.c_uint32, ctypes.POINTER(Entry)]
    dll.ev_problems.argtypes = [ctypes.POINTER(Ring), ctypes.POINTER(Entry), ctypes.c_uint]
    dll.ev_oldest.restype = ctypes.c_uint32
    return dll


def test_ring_keeps_the_last_16_and_drops_exact_repeats(lib):
    ring = Ring()
    for i in range(20):
        assert lib.ev_post(ring, i * 10, 6, b"event %d" % i) == 1
    assert lib.ev_post(ring, 999, 6, b"event 19") == 0  # repeat of the newest
    assert ring.posted == 20 and lib.ev_oldest(ring) == 4
    entry = Entry()
    assert lib.ev_get(ring, 3, entry) == 0 and lib.ev_get(ring, 20, entry) == 0
    assert lib.ev_get(ring, 4, entry) == 1 and entry.text == b"event 4" and entry.ms == 40


def test_problems_are_the_last_eight_errors_and_warnings_oldest_first(lib):
    ring = Ring()
    for i in range(12):
        lib.ev_post(ring, i, 3 if i % 2 == 0 else 4, b"problem %d" % i)
        lib.ev_post(ring, i, 6, b"info %d" % i)
    out = (Entry * 8)()
    count = lib.ev_problems(ring, out, 8)
    assert count == 8
    texts = [out[i].text.decode() for i in range(count)]
    assert all(t.startswith("problem") for t in texts) and texts == sorted(texts, key=lambda t: int(t.split()[1]))
    assert texts[-1] == "problem 11"


def test_long_text_is_cut_at_50_characters(lib):
    ring = Ring()
    lib.ev_post(ring, 1, 3, b"x" * 80)
    entry = Entry()
    lib.ev_get(ring, 0, entry)
    assert len(entry.text) == 50


# ------------------------------------------------------------ visibility.py

def test_error_is_recorded_printed_and_shown_until_acknowledged(vis, capsys):
    text = vis.error("selftest", OSError("can't create thread"))
    assert text == "selftest: OSError can't create thread"
    assert "can't create thread" in capsys.readouterr().out
    fields = vis.screen_fields()
    assert fields["err"] and len(fields["err"]) == 16
    vis.ack()
    assert vis.screen_fields()["err"] is None
    vis.error("again", "boom")
    assert vis.screen_fields()["err"] is not None  # a new error shows again


def test_error_disappears_after_60_seconds(vis):
    vis.error("late", "x")
    now = vis._ticks()
    assert vis.screen_fields(now + 59000)["err"] is not None
    assert vis.screen_fields(now + 61000)["err"] is None


def test_errors_ring_keeps_eight(vis):
    for i in range(12):
        vis.error("e%d" % i, "x")
    assert len(vis.errors()) == 8 and vis.errors()[-1][1].startswith("e11")


def test_events_go_to_the_native_ring(vis, monkeypatch):
    sent = []
    native = types.SimpleNamespace(event=lambda severity, text: sent.append((severity, text)))
    monkeypatch.setitem(sys.modules, "native_core", native)
    vis.service("wifi", "ok", "10.42.0.230")
    vis.service("post", "fail", "import")
    vis.error("mavlink", RuntimeError("bind"))
    assert sent[0] == (6, "WIFI ok 10.42.0.230")
    assert sent[1][0] == 3 and sent[1][1] == "POST fail import"
    assert sent[2] == (3, "mavlink: RuntimeError bind")


def test_boot_model_lists_every_service_with_state_and_detail(vis):
    vis.service("wifi", "ok", "10.42.0.230")
    vis.service("link", "ok", "7447")
    vis.service("mavlink", "run", "starting")
    vis.service("shield", "warn", "chassis off")
    vis.service("post", "run", "imu 3/14", report=False)
    model = vis.boot_model()
    assert [row[0] for row in model["rows"]] == ["WIFI", "LINK TCP", "MAVLINK", "SHIELD", "POST"]
    assert model["rows"][0] == ("WIFI", "OK", "green", "10.42.0.230")
    assert model["rows"][3][1:3] == ("WN", "amber") and model["rows"][4][3] == "imu 3/14"
    assert model["banner"] == ("STARTING", "amber")
    vis.service("post", "fail", "wifi")
    assert vis.boot_model()["banner"] == ("STARTING", "red")


def test_boot_list_owns_the_screen_until_boot_finish(vis):
    assert vis.boot_active()
    vis.boot_finish()
    assert not vis.boot_active()


def test_services_line_is_compact_and_marquee_scrolls(vis):
    vis.service("wifi", "ok", "x")
    vis.service("shield", "fail", "silent")
    svc = vis.screen_fields()["svc"]
    assert svc == (("W", "green"), ("L", "grey"), ("M", "grey"), ("S", "red"), ("P", "grey"))
    assert vis.marquee("short", 0) == "short"
    long = "selftest: OSError can't create thread"
    assert len(vis.marquee(long, 0)) == 16 and vis.marquee(long, 0) != vis.marquee(long, 400)


# ------------------------------------------------------------ the screen

class FakeCanvas:
    def __init__(self):
        self.texts, self.rects = [], []

    def clear(self, color=0):
        self.texts, self.rects = [], []

    def rect(self, x, y, w, h, color):
        self.rects.append((x, y, w, h, color))

    def text(self, s, x, y, scale, color):
        self.texts.append((s, x, y, scale, color))


def test_boot_screen_and_footer_are_drawn(vis):
    from scripts import render_status_preview as preview

    module = preview.load_status_display()
    vis.service("wifi", "ok", "10.42.0.230")
    vis.service("post", "fail", "thread failed")
    canvas = FakeCanvas()
    module.render_boot(canvas, vis.boot_model())
    drawn = {t[0] for t in canvas.texts}
    assert {"WIFI", "OK", "10.42.0.230", "POST", "XX", "thread failed", "STARTING"} <= drawn
    vis.error("selftest", OSError("can't create thread"))
    st = {"svc": vis.screen_fields()["svc"], "err": vis.screen_fields()["err"]}
    footer = FakeCanvas()
    module._footer(footer, st)
    assert footer.texts and footer.texts[0][4] == module.RED and footer.texts[0][2] >= 119
    vis.ack()
    st = {"svc": vis.screen_fields()["svc"], "err": None}
    footer = FakeCanvas()
    module._footer(footer, st)
    assert [t[0] for t in footer.texts] == ["W", "L", "M", "S", "P"]


def test_full_status_render_still_fits_with_the_footer(vis):
    from scripts import render_status_preview as preview

    module = preview.load_status_display()
    canvas = module.Canvas()
    module.render(canvas, {"svc": vis.screen_fields()["svc"], "err": "selftest: OSError", "ip": "10.0.0.2"})
    module.render(canvas, {"chassis": "off"})  # without visibility fields: unchanged


# ------------------------------------------------------------ the synchronous boot POST

class FakeNst:
    def __init__(self):
        self.stored = []

    def boot(self):
        return {"deep_wake": False}

    def plan(self, motor, demand, demand_motors):
        return (False, 0)

    def hw(self):
        return {"cpu": (1, 0, 40), "i2c": (1, 0, 1), "imu": (1, 0, 1000), "shield": (2, 8, 1),
                "battery": (1, 0, 4000)}

    def store(self, results, reasons, trigger, motors, running, text=None, sev=6):
        self.stored.append((bytes(results), running, text))

    def request(self):
        return 0


def test_boot_post_runs_synchronously_without_a_thread_and_records_stages(vis, monkeypatch):
    nst = FakeNst()
    native = types.SimpleNamespace(
        event=lambda *a: None, health=lambda: {}, modules=lambda: [], drivers=lambda: {},
        sonar=lambda: (0, 0, 0, "stale"), color_sensor=lambda: (0, 0, 0, "stale"))
    monkeypatch.setitem(sys.modules, "native_selftest", nst)
    monkeypatch.setitem(sys.modules, "native_core", native)
    selftest = load("selftest", CORE / "selftest.py")
    selftest._sleep_ms = lambda ms: None
    started = []
    selftest._thread = types.SimpleNamespace(start_new_thread=lambda *a: started.append(a),
                                             stack_size=lambda n: None)
    assert selftest.start(None, False) is True
    assert not started  # no thread for the boot POST
    assert selftest.stage.startswith("done")
    assert nst.stored and nst.stored[-1][1] is False  # published as finished
    state = vis.states()
    assert state["post"][0] in ("ok", "warn", "fail") and state["shield"][0] == "warn"


def test_a_failing_boot_post_is_reported_not_swallowed(vis, monkeypatch, capsys):
    nst = FakeNst()
    nst.hw = lambda: (_ for _ in ()).throw(OSError("i2c bus"))
    native = types.SimpleNamespace(event=lambda *a: None, health=lambda: {}, modules=lambda: [],
                                   drivers=lambda: {}, sonar=lambda: (0, 0, 0, "stale"),
                                   color_sensor=lambda: (0, 0, 0, "stale"))
    monkeypatch.setitem(sys.modules, "native_selftest", nst)
    monkeypatch.setitem(sys.modules, "native_core", native)
    selftest = load("selftest", CORE / "selftest.py")
    selftest._sleep_ms = lambda ms: None
    selftest.start(None, False)
    out = capsys.readouterr().out
    assert "hw: OSError('i2c bus')" in selftest.last_error or "i2c bus" in out


def test_rerun_without_a_thread_reports_instead_of_failing_silently(vis, monkeypatch):
    nst = FakeNst()
    nst.request = lambda: 1
    monkeypatch.setitem(sys.modules, "native_selftest", nst)
    monkeypatch.setitem(sys.modules, "native_core", types.SimpleNamespace(event=lambda *a: None))
    selftest = load("selftest", CORE / "selftest.py")
    selftest._thread = types.SimpleNamespace(start_new_thread=lambda *a: (_ for _ in ()).throw(
        OSError("can't create thread")), stack_size=lambda n: None)
    selftest.poll()
    assert "rerun thread" in vis.errors()[-1][1]
    assert selftest._rerun is False


# ------------------------------------------------------------ no silent failure in main_wifi.py

def _silent_handlers(tree):
    silent = []
    for node in ast.walk(tree):
        if isinstance(node, ast.ExceptHandler):
            body = [n for n in node.body if not isinstance(n, ast.Expr) or not isinstance(n.value, ast.Constant)]
            if all(isinstance(n, ast.Pass) for n in body):
                silent.append(node.lineno)
    return silent


def test_main_wifi_has_no_silent_except():
    tree = ast.parse((CORE / "main_wifi.py").read_text())
    assert _silent_handlers(tree) == []
    # every handler reports: _err(...), _svc(...), print(...) or re-raises
    for node in ast.walk(tree):
        if isinstance(node, ast.ExceptHandler):
            names = {n.func.id for n in ast.walk(node) if isinstance(n, ast.Call) and isinstance(n.func, ast.Name)}
            attrs = {n.func.attr for n in ast.walk(node) if isinstance(n, ast.Call) and isinstance(n.func, ast.Attribute)}
            raises = any(isinstance(n, ast.Raise) for n in ast.walk(node))
            fallback = any(isinstance(n, ast.Call) and getattr(n.func, "attr", "") == "config" for n in ast.walk(node))
            assert raises or fallback or names & {"_err", "_svc", "print", "_shield_state"} or attrs & {"error"}, node.lineno


def test_service_starts_are_visible_in_main_wifi():
    text = (CORE / "main_wifi.py").read_text()
    for needle in ('_svc("wifi", "ok", ip)', '_svc("link", "ok"', '_svc("mavlink", "ok"', 'status_display.start()',
                   "selftest.start(_wlan", "_vis.boot_finish()"):
        assert needle in text
    assert "_thread" not in text


def test_selftest_boot_and_display_start_do_not_swallow():
    for name, functions in (("selftest.py", ("start", "poll", "_thread_start")), ("status_display.py", ("start",))):
        tree = ast.parse((CORE / name).read_text())
        for node in ast.walk(tree):
            if isinstance(node, ast.FunctionDef) and node.name in functions:
                assert _silent_handlers(node) == [], (name, node.name)


# ------------------------------------------------------------ robot_log.py and the MAVLink side

def test_robot_log_formats_and_decodes():
    import robot_log

    assert robot_log.format_text(3, "POST imu fail", "12:00:00") == "12:00:00 ERROR POST imu fail"
    assert "below the 40960 B target" in robot_log.format_mem(7288, 11267, "12:00:00")
    assert "below" not in robot_log.format_mem(50000, 90000, "12:00:00")
    fake = types.SimpleNamespace(get_type=lambda: "STATUSTEXT", severity=4, text="power: chassis off\x00\x00")
    assert robot_log.decode(fake) == ("text", 4, "power: chassis off")
    named = types.SimpleNamespace(get_type=lambda: "NAMED_VALUE_INT", name="om_iram", value=45000)
    assert robot_log.decode(named) == ("mem", "om_iram", 45000)


def test_mavlink_replays_the_ring_when_a_peer_appears():
    source = (CORE / "native_mavlink.c").read_text()
    body = source[source.index("static void send_events("):source.index("static void serve(")]
    assert "have_peer && !*was_peer" in body and "openmbot_event_oldest()" in body
    assert "mavlink_msg_statustext_pack" in body and '"om_iram"' in body and '"om_ifree"' in body
    serve = source[source.index("static void serve("):]
    assert serve.index("send_events(") < serve.index("debug_gate_open(DEBUG_GATE_MAVLINK)")  # also in debug mode


def test_native_core_exposes_errors_event_and_mem():
    core = (CORE / "native_core.c").read_text()
    for needle in ("STORE(MP_QSTR_errors, errors_list())", "STORE(MP_QSTR_mem, mem_dict())", "MP_QSTR_event"):
        assert needle in core
