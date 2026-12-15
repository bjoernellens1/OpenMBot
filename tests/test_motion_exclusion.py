"""One motor authority across protocols: the real motion.c, Link dispatch and MAVLink command logic on the host.

tests/exclusion_host.c compiles firmware/core/motion.c, native_link.c (Link USB and TCP sessions) and
native_mavlink_cmd.c against ESP-IDF/MicroPython stubs (tests/host_stubs). The lease expiry of the control task
is mirrored by t_tick().
"""
import ctypes
import shutil
import subprocess
from pathlib import Path

import pytest

from test_mavlink_m3 import PSK, Sender

ROOT = Path(__file__).resolve().parent.parent
USB, TCP = 0, 1
HELLO, ARM, DRIVE, STOP = 1, 6, 7, 8
MOTION_LINK, MOTION_PYTHON, MOTION_LINK_TCP, MOTION_GAMEPAD, MOTION_MAVLINK = 1, 2, 3, 4, 5
STOP_REQUESTED, STOP_EXPIRED, STOP_SESSION_CHANGED = 1, 2, 5
DRIVE_PAYLOAD = (150).to_bytes(2, "little", signed=True) + (0).to_bytes(2, "little") + (300).to_bytes(2, "little")


@pytest.fixture(scope="module")
def lib(tmp_path_factory):
    cc = shutil.which("cc") or shutil.which("gcc")
    if cc is None:
        pytest.skip("no host C compiler")
    out = tmp_path_factory.mktemp("excl") / "excl.so"
    core = ROOT / "firmware/core"
    subprocess.run([cc, "-O1", "-std=gnu11", "-w", "-shared", "-fPIC", "-DOPENMBOT_HOST_TEST", "-DOPENMBOT_MOTION=1", "-DOPENMBOT_HW=1",
                    "-DOPENMBOT_LINK_TCP=1", "-I", str(ROOT / "tests/host_stubs"), "-I", str(core),
                    "-I", str(core / "drivers"), "-o", str(out), str(ROOT / "tests/exclusion_host.c"),
                    str(core / "native_link.c"), str(core / "native_mavlink_cmd.c"), str(core / "control_params.c"),
                    str(core / "control_logic.c"), str(core / "motion_profile.c"), "-lm"], check=True)
    dll = ctypes.CDLL(str(out))
    dll.t_init.argtypes = [ctypes.c_char_p]
    dll.t_feed.argtypes = [ctypes.c_char_p, ctypes.c_int, ctypes.c_int64]
    dll.t_tick.argtypes = [ctypes.c_int64]
    dll.t_time.argtypes = [ctypes.c_int64]
    dll.t_set_power_block.argtypes = [ctypes.c_int]
    dll.t_link_open.argtypes = [ctypes.c_int]
    dll.t_link_request.argtypes = [ctypes.c_int, ctypes.c_int, ctypes.c_char_p, ctypes.c_int]
    return dll


class Bench:
    def __init__(self, lib):
        self.lib = lib
        self.now = 1_000_000
        lib.t_init(PSK)
        self.sender = Sender()
        for index in (USB, TCP):
            lib.t_link_open(index)

    def advance(self, dt_us):
        self.now += dt_us
        self.lib.t_tick(self.now)

    def mav(self, data):
        self.lib.t_feed(data, len(data), self.now)

    def state(self):
        values = (ctypes.c_int32 * 4)()
        self.lib.t_state(values)
        return dict(zip(["owner", "driving", "stop", "disarms"], values))

    def link(self, index, op, payload=b""):
        self.lib.t_time(self.now)
        return self.lib.t_link_request(index, op, payload, len(payload))

    def hello(self, index):
        assert self.link(index, HELLO) == 1  # first payload byte is the firmware major version

    def py_arm(self):
        out = (ctypes.c_int32 * 1)()
        self.lib.t_python_arm(out)
        return bool(out[0])

    def pad_arm(self):
        out = (ctypes.c_int32 * 1)()
        self.lib.t_gamepad_arm(out)
        return bool(out[0])

    def mavlink_arm(self):
        self.mav(self.sender.arm())
        return self.state()["owner"] == MOTION_MAVLINK

    def mavlink_drive(self):
        self.mav(self.sender.setpoint(0.12, 0.0))


@pytest.fixture
def bench(lib):
    return Bench(lib)


def stream(bench, seconds, probe=None):
    """MAVLink setpoints every 100 ms (lease 300 ms) with the control tick every 10 ms."""
    for step in range(int(seconds * 100)):
        if step % 10 == 0:
            bench.mavlink_drive()
            if probe is not None:
                probe()
        bench.advance(10_000)


def test_mavlink_streaming_refuses_every_other_arm(bench):
    assert bench.mavlink_arm()
    bench.mavlink_drive()
    for index in (USB, TCP):
        bench.hello(index)  # connecting never disarms the owner
        assert bench.link(index, ARM) == 0
    assert bench.state()["owner"] == MOTION_MAVLINK and bench.state()["disarms"] == 0
    assert not bench.py_arm() and not bench.pad_arm()
    assert bench.link(TCP, DRIVE, DRIVE_PAYLOAD) == 0  # a Link drive without the lease is refused too
    assert bench.state()["owner"] == MOTION_MAVLINK and bench.state()["disarms"] == 0


def test_link_tcp_connecting_during_the_exact_hardware_pattern(bench):
    """MAVLink streams 0.12 m/s every 0.1 s; a Link TCP client connects at 0.8 s and tries to arm."""
    assert bench.mavlink_arm()
    attempts = []

    def probe():
        if bench.now - 1_000_000 >= 800_000:
            if not attempts:
                bench.hello(TCP)
            attempts.append(bench.link(TCP, ARM))

    stream(bench, 2.5, probe)
    assert attempts and not any(attempts)
    state = bench.state()
    assert state["owner"] == MOTION_MAVLINK and state["driving"] and state["disarms"] == 0


def test_link_holding_motion_refuses_mavlink_arm(bench):
    for index, owner in ((USB, MOTION_LINK), (TCP, MOTION_LINK_TCP)):
        bench.lib.t_init(PSK)
        bench.sender = Sender()
        bench.hello(index)
        assert bench.link(index, ARM) == 1
        assert bench.state()["owner"] == owner
        assert not bench.mavlink_arm()
        bench.mavlink_drive()
        assert bench.state()["owner"] == owner and bench.state()["disarms"] == 0
        bench.hello(TCP if index == USB else USB)  # the other Link transport connecting changes nothing
        assert bench.state()["owner"] == owner


def test_stop_is_always_allowed(bench):
    assert bench.mavlink_arm()
    bench.hello(TCP)
    assert bench.link(TCP, STOP) == 1  # Link STOP disarms whoever holds motion, by design
    assert bench.state()["owner"] == 0 and bench.state()["stop"] == STOP_REQUESTED
    assert bench.mavlink_arm()
    bench.mav(Sender(key=None).arm(0.0))  # an unsigned MAVLink disarm
    assert bench.state()["owner"] == 0


def test_a_session_releases_only_its_own_arm_when_it_says_hello_again(bench):
    bench.hello(TCP)
    assert bench.link(TCP, ARM) == 1
    bench.hello(TCP)
    assert bench.state()["owner"] == 0 and bench.state()["stop"] == STOP_SESSION_CHANGED
    assert bench.link(TCP, ARM) == 1


def test_no_gap_between_overlapping_mavlink_commands(bench):
    assert bench.mavlink_arm()
    seen = []
    stream(bench, 3.0, lambda: seen.append(bench.link(TCP, ARM) if bench.state()["owner"] == 0 else 0))
    assert not any(seen)
    state = bench.state()
    assert state["owner"] == MOTION_MAVLINK and state["disarms"] == 0
    # once the stream stops the lease expires and the next controller may take over (no hidden latch)
    bench.advance(400_000)
    assert bench.state()["owner"] == 0 and bench.state()["stop"] == STOP_EXPIRED
    bench.hello(TCP)
    assert bench.link(TCP, ARM) == 1


CHASSIS_OFF, BATTERY_CRITICAL = 10, 11  # motion_stop_t
MAVCMD_CHASSIS_OFF, MAVCMD_BATTERY_CRITICAL = 15, 16


def test_chassis_off_refuses_every_arm_with_an_explicit_reason(bench):
    bench.lib.t_set_power_block(1)
    assert not bench.py_arm() and not bench.pad_arm()
    assert bench.state()["owner"] == 0 and bench.state()["stop"] == CHASSIS_OFF  # not "wheel stalled"
    bench.hello(TCP)
    assert bench.link(TCP, ARM) == 0
    assert bench.state()["stop"] == CHASSIS_OFF
    assert not bench.mavlink_arm()


def test_battery_critical_refuses_arming_with_its_own_code(bench):
    bench.lib.t_set_power_block(2)
    assert not bench.py_arm()
    assert bench.state()["stop"] == BATTERY_CRITICAL
    bench.lib.t_set_power_block(0)
    assert bench.py_arm()  # the gate lifts as soon as the supply is back


def test_running_drive_stops_when_the_chassis_goes_off(bench):
    assert bench.mavlink_arm()
    bench.mavlink_drive()
    assert bench.state()["driving"]
    bench.lib.t_set_power_block(1)
    bench.advance(10_000)
    state = bench.state()
    assert state["owner"] == 0 and not state["driving"] and state["stop"] == CHASSIS_OFF
    bench.lib.t_set_power_block(0)
    bench.advance(10_000)
    assert bench.mavlink_arm()


def test_control_task_checks_the_chassis_gate_before_the_lease():
    source = (ROOT / "firmware/core/motion.c").read_text()
    control = source[source.index("static void control(void *arg)"):]
    assert "openmbot_motion_arm_block() == MOTION_CHASSIS_OFF" in control
    assert control.index("MOTION_CHASSIS_OFF") < control.index("MOTION_EXPIRED")
