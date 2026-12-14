"""Verify C4 command authority and an independently clocked QEMU shield model."""

import argparse
import hashlib
from concurrent.futures import ThreadPoolExecutor
from contextlib import contextmanager
import json
from math import hypot, isfinite
from pathlib import Path
import re
from select import select
import shutil
import struct
import subprocess
from tempfile import TemporaryDirectory
from threading import Event, Lock
from time import monotonic, sleep

from openmbot import NativeRobot, _motion_wire as motion, link
from openmbot.sim import Robot, Room, _BODY_RADIUS_M
from openmbot.virtual_mbuild import Mbot2Peer
from scripts.probe_link_qemu import Probe, enter_maintenance
from scripts.qemu_console import (
    boot_qemu, connect_uart, local_socket_address, read_console, read_program, send_program,
)
from scripts.qemu_latch_monitor import LatchMonitor, word_symbol_address
from scripts.qemu_mbuild_smoke import _ENCODER_REQUESTS, _FLASH_SIZE, _read_mbuild_query


_REFUSED = "Native emulated command refused"
_SYMBOLS = ("c4_output_generation", "c4_output_setpoint", "c4_output_lease_ms", "c4_stop_reason")
_STOP, _LEASE, _STALE, _STALL, _SESSION, _VM_RESET = range(1, 7)
_PYTHON_PROGRAM = """import time, gc, machine, native_motion

rtc = machine.RTC()
if rtc.memory() != b"c4-soft-reset-fixture":
    rtc.memory(b"c4-soft-reset-fixture")
    time.sleep_ms(1450)
    assert native_motion.arm()
    assert native_motion.drive(0, 1.5, 0.5)
{snapshot_check}    begin = time.ticks_ms()
    while time.ticks_diff(time.ticks_ms(), begin) < 280:
        values = [bytearray(512) for _ in range(32)]
        gc.collect()
    machine.soft_reset()
"""
_SNAPSHOT_CHECK = """    import native_recording
    try:
        native_recording.snapshot(1)
    except RuntimeError as error:
        assert str(error) == 'recording export requires Link maintenance'
    else:
        raise AssertionError('snapshot accepted while armed')
"""


class Shield:
    """Apply each new generation once using a lease on the host's monotonic clock."""

    def __init__(self, room, *, encoder_offset_deg=0):
        self.model = Robot(room=room)
        self.peer = Mbot2Peer(self.model, encoder_offset_deg=encoder_offset_deg)
        self.encoder_offset_deg = encoder_offset_deg
        self.encoder_jumps = None
        self.clock = monotonic()
        self.generation = 0
        self.muted_encoders = ()
        self.lock = Lock()

    def _advance(self):
        now = monotonic()
        self.model.advance(now - self.clock)
        self.clock = now

    def feed(self, request):
        with self.lock:
            self._advance()
            if request in self.muted_encoders:
                return None
            if self.encoder_jumps is not None and request in self.encoder_jumps:
                self.encoder_jumps[request] += 2048
                offset = self.encoder_offset_deg + self.encoder_jumps[request]
                return Mbot2Peer(self.model, encoder_offset_deg=offset).feed(request)
            return self.peer.feed(request)

    def mute_encoders(self, requests):
        with self.lock:
            self.muted_encoders = requests

    def inject_encoder_outliers(self):
        with self.lock:
            self.encoder_jumps = dict.fromkeys(_ENCODER_REQUESTS, 0)

    def snapshot(self):
        with self.lock:
            self._advance()
            return self.model.read()

    def apply(self, generation, word, lifetime_ms):
        with self.lock:
            self._advance()
            if generation == 0:
                self.model.stop()
            elif generation != self.generation:
                linear, angular = struct.unpack("<hh", word.to_bytes(4, "little"))
                if not 1 <= lifetime_ms <= motion.MAX_LIFETIME_MS:
                    raise RuntimeError("the shield received an unbounded lease")
                self.model.command_velocity(linear / 1000, angular / 1000, lifetime_ms / 1000)
                self.generation = generation
            return self.model.read()


class Witness:
    def __init__(self, monitor, addresses, shield):
        self.monitor = monitor
        self.addresses = addresses
        self.shield = shield

    def observe(self, *, deliver=True):
        epoch, setpoint, lease, reason = self.addresses
        for _ in range(3):
            generation = self.monitor.read_word(epoch)
            word = self.monitor.read_word(setpoint)
            duration = self.monitor.read_word(lease)
            stop_reason = self.monitor.read_word(reason)
            if generation == self.monitor.read_word(epoch):
                snapshot = (self.shield.apply(generation, word, duration) if deliver
                            else self.shield.snapshot())
                return generation, word, duration, stop_reason, snapshot
        raise RuntimeError("the motion generation changed during every mailbox observation")

    def await_state(self, condition, label, timeout=1.2, *, deliver=True):
        deadline = monotonic() + timeout
        while monotonic() < deadline:
            state = self.observe(deliver=deliver)
            if condition(state):
                return state
            sleep(0.005)
        raise RuntimeError(f"the emulated authority did not reach {label}: {state}")


@contextmanager
def fixture(qemu, directory, addresses, room, *, encoder_offset_deg=0):
    shield = Shield(room, encoder_offset_deg=encoder_offset_deg)
    stop = Event()

    def serve(bus):
        while not stop.is_set():
            if select((bus,), (), (), 0.1)[0]:
                reply = shield.feed(_read_mbuild_query(bus))
                if reply is None:
                    continue
                if not reply:
                    raise RuntimeError("the native guest sent an unexpected mBuild request")
                bus.sendall(reply)

    with boot_qemu(qemu, directory, uart2=True, monitor=True) as process:
        console = directory / "console.sock"
        deadline = monotonic() + 8
        while not console.is_socket():
            if process.poll() is not None or monotonic() >= deadline:
                raise RuntimeError("QEMU did not open the motion console")
            sleep(0.01)
        with local_socket_address(console) as address, NativeRobot.connect_emulated(
            address, wait_for_startup=True,
        ) as initial:
            with connect_uart(directory / "mbuild.sock", process) as bus:
                with LatchMonitor(directory / "monitor.sock") as monitor, ThreadPoolExecutor(1) as pool:
                    peer = pool.submit(serve, bus)
                    try:
                        yield Witness(monitor, addresses, shield), initial, address
                    finally:
                        stop.set()
                        peer.result(timeout=3)


def refused(action):
    try:
        action()
    except RuntimeError as error:
        if str(error) == _REFUSED:
            return
        raise
    raise RuntimeError("the authority accepted a command that should have been refused")


def wait_sensors(robot):
    deadline = monotonic() + 2
    while monotonic() < deadline:
        sensor = robot.read_sensors()
        if sensor.left_encoder_rad is not None and sensor.right_encoder_rad is not None:
            return sensor
        sleep(0.01)
    raise RuntimeError("fresh encoder feedback was unavailable")


def drive(robot, observe, linear=0.1, angular=0, lifetime=0.45):
    wait_sensors(robot)
    robot.arm()
    robot.command_velocity(linear, angular, lifetime)
    return observe.await_state(lambda state: state[0] != 0, "active command")


def health(console):
    console.sendall(b"\x01")
    read_console(console, b"CTRL-B to exit\r\n>", "enter motion diagnostics")
    send_program(console, "import json, native_motion; print(json.dumps(native_motion.health()))")
    return json.loads(read_program(console, "motion health"))


def control_timing(console):
    send_program(console, "read_timing = getattr(native_motion, 'timing', None); "
                          "print(json.dumps(read_timing() if read_timing else None))")
    timing = json.loads(read_program(console, "motion timing"))
    if timing is None:
        return None

    bins = timing.pop("jitter_bins")
    width = timing.pop("jitter_bin_us")
    maximum = timing["max_abs_jitter_us"]
    total = sum(bins)
    if not (total > 0 and width > 0 and timing["max_decision_us"] > 0
            and max(index for index, count in enumerate(bins) if count)
            == min(maximum // width, len(bins) - 1)):
        raise RuntimeError(f"inconsistent control timing: {timing}, bins={bins}")
    timing["samples"] = total
    for percentile in (50, 95, 99):
        rank = (total * percentile + 99) // 100
        for index, count in enumerate(bins):
            rank -= count
            if rank <= 0:
                upper = maximum if index == len(bins) - 1 else min(maximum, (index + 1) * width - 1)
                timing[f"p{percentile}_abs_jitter_us"] = [index * width, upper]
                break
    return timing


def check_placement(console, placement, report):
    send_program(console, "import native_core; print(json.dumps(native_core.placement()))")
    dump, _, tasks = read_program(console, "CPU placement and interrupt routes").rpartition("\n")
    names = ("vm", "acquisition", "control", "transport", "recording", "odometry")
    affinity = dict(zip(names, json.loads(tasks), strict=True))
    expected = {
        "vm": 1,
        "acquisition": 0,
        "control": 0 if placement == "S1" else 1,
        "transport": 0,
        "recording": -1 if placement == "S3" else 0,
        "odometry": 0 if placement == "S1" else 1,
    }
    interrupts = {}
    cpu = None
    for line in dump.splitlines():
        heading = re.fullmatch(r"CPU (\d+) interrupt status:", line)
        if heading:
            cpu = int(heading[1])
            continue
        for source in re.findall(r"\bUART[02]\b", line):
            interrupts.setdefault(source, []).append(cpu)
    report["placement"] = {"profile": placement, "task_affinity": affinity, "uart_routes": interrupts}
    if affinity != expected or interrupts != {"UART0": [1], "UART2": [0]}:
        raise RuntimeError(f"unexpected {placement} task affinity or UART interrupt route")


def host_cases(qemu, directory, addresses, report, *, placement=None):
    with fixture(qemu, directory, addresses, Room()) as (observe, initial, address):
        with initial as robot:
            refused(lambda: robot.command_velocity(0.1, 0, 0.45))
            wait_sensors(robot)
            robot.arm()
            wire = robot._client
            assert wire.request(motion.DRIVE, struct.pack(motion.DRIVE_FORMAT, 401, 0, 100)) == motion.REFUSED
            assert wire.request(motion.DRIVE, b"") == motion.REFUSED
            robot.command_velocity(0, 1.5, 0.45)
            active = observe.await_state(lambda x: x[0] != 0, "turn setpoint")
            refused(lambda: robot.command_velocity(0.1, 0, 0.45))
            for _ in range(10):
                observe.observe()
                sleep(0.005)
            robot.stop()
            stopped = observe.await_state(lambda x: x[:2] == (0, 0) and x[3] == _STOP, "explicit stop")
            assert stopped[4].left_encoder_rad < 0 < stopped[4].right_encoder_rad
            assert stopped[4].left_wheel_rad_s == stopped[4].right_wheel_rad_s == 0
            refused(lambda: robot.command_velocity(0.1, 0, 0.45))
            report["explicit_stop"] = {"generation": active[0], "yaw_rad": stopped[4].yaw_rad}

            active = drive(robot, observe, lifetime=0.35)
            with observe.monitor.paused():
                # No guest timer, CPU or bus traffic can end the virtual shield lease.
                deadline = monotonic() + 0.55
                while monotonic() < deadline:
                    current = observe.observe()
                    assert current[:3] == active[:3]
                    if current[4].left_wheel_rad_s == current[4].right_wheel_rad_s == 0:
                        break
                    sleep(0.008)
                else:
                    raise RuntimeError("the virtual shield retained output while the guest was paused")
            report["independent_virtual_shield_lease"] = {"stopped_while_guest_output_was_active": True}
            observe.await_state(lambda x: x[0] == 0, "guest clears power after peer stop")

            drive(robot, observe, lifetime=0.4)
            robot.stop()
            lost = observe.await_state(lambda x: x[0] == 0, "native stop during bus loss", deliver=False)
            assert lost[4].linear_mps > 0
            elapsed = observe.await_state(lambda x: x[4].linear_mps == 0,
                                          "virtual shield expires without a stop frame", deliver=False)
            assert elapsed[0] == 0
            report["lost_stop_delivery"] = {"virtual_shield_expired": True}

            drive(robot, observe)
            observe.shield.mute_encoders(_ENCODER_REQUESTS)
            observe.await_state(lambda x: x[0] == 0 and x[3] == _STALE, "missing encoder stop")
            observe.shield.mute_encoders(())
            report["encoder_loss"] = {"native_disarmed": True}

            wire.sequence = 0x3FFFFFFE
            drive(robot, observe)
            assert wire.sequence >= 0x40000000
            previous_session = wire.session
            # Exercise the proposed UART wake preamble with the guest awake.
            wire.wire.sendall(b"\x55" * 16 + b"\0\0")
            wire.hello()
            assert wire.session != previous_session
            observe.await_state(lambda x: x[0] == 0 and x[3] == _SESSION, "fresh HELLO revokes the active lease")
            refused(lambda: robot.command_velocity(0.1, 0, 0.45))
            report["renewed_session"] = {"awake_uart_preamble": True, "active_lease_revoked": True}

            active = drive(robot, observe, lifetime=0.3)
            retired_session = wire.session
            retired_sequence = wire.sequence
        stopped = observe.await_state(lambda x: x[0] == 0 and x[3] == _LEASE, "lease expiry after detach")
        report["detached"] = {"generation": active[0], "stopped": stopped[4].linear_mps == 0}

        with NativeRobot.connect_emulated(address) as robot:
            fresh = robot._client.wire
            refused(lambda: robot.command_velocity(0.1, 0, 0.4))
            assert robot._client.session != retired_session
            stale = link.encode(motion.DRIVE, retired_session, retired_sequence + 1,
                                struct.pack(motion.DRIVE_FORMAT, 100, 0, 300))
            fresh.sendall(stale)
            if select((fresh,), (), (), 0.12)[0]:
                raise RuntimeError("the device answered a retired motion session")
            drive(robot, observe)
            enter_maintenance(robot._client, report)
            observe.await_state(lambda x: x[0] == 0, "maintenance handover clears output")
            report["control_health"] = health(fresh)
            timing = control_timing(fresh)
            if timing is not None:
                report["control_timing"] = timing
            if placement:
                check_placement(fresh, placement, report)
            send_program(fresh, "import native_motion; assert not native_motion.arm(); "
                               "print(native_motion.watchdog_witness(False))")
            if read_program(fresh, "disarmed watchdog trigger") != "True":
                raise RuntimeError("QEMU watchdog test was refused during disarmed maintenance")
            probe = Probe(fresh)
            probe.wait_for(link.STARTUP_DELIMITERS)
            probe.hello()
            assert observe.observe()[0] == 0
            assert probe.request(motion.DRIVE, struct.pack(motion.DRIVE_FORMAT, 100, 0, 300)) == motion.REFUSED
            enter_maintenance(probe, report)
            report["watchdog_recovered"] = health(fresh)[1]
            if not report["watchdog_recovered"]:
                raise RuntimeError("guest reset cause did not confirm the task watchdog")
            send_program(fresh, "import native_motion; native_motion.watchdog_witness(True)")
            probe = Probe(fresh)
            probe.wait_for(link.STARTUP_DELIMITERS)
            probe.hello()
            assert observe.observe()[0] == 0
            enter_maintenance(probe, report)
            report["interrupt_watchdog_recovered"] = health(fresh)[7]
            if not report["interrupt_watchdog_recovered"]:
                raise RuntimeError("guest reset cause did not confirm the interrupt watchdog")


def stall_case(qemu, directory, addresses, report):
    with fixture(qemu, directory, addresses, Room(max_x_m=_BODY_RADIUS_M)) as (observe, initial, _):
        with initial as robot:
            drive(robot, observe, lifetime=0.5)
            stalled = observe.await_state(lambda x: x[0] == 0 and x[3] == _STALL, "fresh-encoder stall")
            assert stalled[4].collided
            assert stalled[4].left_encoder_rad == stalled[4].right_encoder_rad == 0
            wait_sensors(robot)
            refused(lambda: robot.command_velocity(0.1, 0, 0.45))
            report["mechanical_stall"] = {"fresh_encoders": True, "disarmed": True}


def python_case(qemu, directory, addresses, report, *, check_snapshot=False):
    path = directory / "program.py"
    path.write_text(_PYTHON_PROGRAM.format(snapshot_check=_SNAPSHOT_CHECK if check_snapshot else ""), encoding="utf-8")
    flash = f"{directory / 'flash.bin'}@@0x610000"
    subprocess.run(["mcopy", "-i", flash, path, "::main.py"], check=True, timeout=8)
    with fixture(qemu, directory, addresses, Room()) as (observe, initial, _):
        with initial as robot:
            active = observe.await_state(lambda x: x[0] != 0, "Python command", timeout=5)
            assert active[1] == int.from_bytes(struct.pack("<hh", 0, 1500), "little")
            refused(robot.arm)
            robot._client.ping(b"Link while Python owns motion")
            stopped = observe.await_state(lambda x: x[0] == 0 and x[3] == _VM_RESET, "Python soft reset")
            assert stopped[4].left_wheel_rad_s == stopped[4].right_wheel_rad_s == 0
            refused(lambda: robot.command_velocity(0.1, 0, 0.45))
            report["python_and_link"] = {"same_authority": True, "soft_reset_disarmed": True}
            if check_snapshot:
                report["python_and_link"]["armed_snapshot_refused"] = True


def _admitted_pair_freshness(console, shield, report):
    send_program(console, """import gc, time
expected = tuple(wheel[4] for wheel in native_core.encoders())
assert None not in expected
gc.collect()
baseline = None
result = None
deadline = time.ticks_add(time.ticks_us(), 800000)
while time.ticks_diff(deadline, time.ticks_us()) > 0:
    wheels = native_core.encoders()
    before = time.ticks_us()
    estimate = native_odom.read()
    after = time.ticks_us()
    if estimate is None:
        continue
    near_cutoff = False
    if (tuple(wheel[4] for wheel in wheels) == expected
            and tuple(wheel[2] for wheel in wheels) == estimate['wheel_sequences']
            and estimate['quality'] == 'wheel_only'):
        if baseline is None:
            print('admitted odometry pair captured')
        baseline = (min(wheel[1] for wheel in wheels), estimate['time_us'])
    elif baseline is not None:
        oldest, newest = baseline
        oldest_ticks = time.ticks_add(0, oldest)
        oldest_age_min = time.ticks_diff(before, oldest_ticks)
        newest_age_max = time.ticks_diff(after, time.ticks_add(0, newest))
        near_cutoff = oldest_age_min >= 75000 and newest_age_max <= 80000
        if (oldest_age_min > 80000 and newest_age_max <= 80000
                and estimate['time_us'] > newest and estimate['wheel_age_us'] <= 80000):
            result = {'accepted_oldest_age_min_us': oldest_age_min,
                      'accepted_oldest_age_max_us': time.ticks_diff(after, oldest_ticks),
                      'accepted_newest_age_max_us': newest_age_max,
                      'latest_pair_age_us': estimate['wheel_age_us'],
                      'reported_admitted_age_us': estimate.get('admitted_wheel_age_us'),
                      'quality': estimate['quality'], 'speed_mps': estimate['forward_mps']}
            break
    if not near_cutoff:
        time.sleep_ms(1)
print(json.dumps(result))
""")
    read_console(console, b"admitted odometry pair captured\r\n", "capture admitted wheel pair")
    shield.inject_encoder_outliers()
    response = read_console(console, b"\x04>", "sample rejected wheels at the freshness cutoff")
    assert response.endswith(b"\x04\x04>"), response
    result = json.loads(response[:-3])
    assert result is not None, "no rejected pair observed while only the older admitted wheel had expired"
    report["admitted_pair_freshness"] = result
    assert result["quality"] == "stale" and result["speed_mps"] is None, result
    age = result["reported_admitted_age_us"]
    assert age is not None and result["accepted_oldest_age_min_us"] <= age <= result["accepted_oldest_age_max_us"], result


def odometry_case(qemu, directory, addresses, report):
    # The straight segment advances both wheels more than 64 degrees. The
    # following turn reverses the left wheel across the same counter boundary.
    offset = (1 << 31) - 1 - 64
    with fixture(qemu, directory, addresses, Room(), encoder_offset_deg=offset) as (observe, initial, _):
        with initial as robot:
            before = wait_sensors(robot)
            assert before.left_encoder_rad > 0 and before.right_encoder_rad > 0, before
            sleep(0.15)
            drive(robot, observe, linear=0.1, lifetime=0.5)
            observe.await_state(lambda x: x[0] == 0 and x[3] == _LEASE, "odometry straight segment")
            straight = wait_sensors(robot)
            assert straight.left_encoder_rad < 0 and straight.right_encoder_rad < 0, straight
            drive(robot, observe, linear=0, angular=1.2, lifetime=0.5)
            truth = observe.await_state(lambda x: x[0] == 0 and x[3] == _LEASE,
                                        "odometry turn segment")[4]
            turned = wait_sensors(robot)
            assert turned.left_encoder_rad > 0 and turned.right_encoder_rad < 0, turned
            enter_maintenance(robot._client, report)
            console = robot._client.wire
            console.sendall(b"\x01")
            read_console(console, b"CTRL-B to exit\r\n>", "enter odometry diagnostics")

            def sample(program="print(json.dumps(native_odom.read()))"):
                send_program(console, program)
                return json.loads(read_program(console, "odometry snapshot"))

            def wait_fresh_odometry():
                deadline = monotonic() + 1
                value = sample()
                while value is None or value["quality"] != "wheel_only":
                    if monotonic() >= deadline:
                        raise RuntimeError(f"fresh odometry did not follow the encoder pair: {value}")
                    sleep(0.02)
                    value = sample()
                return value

            sample("import json, native_core, native_odom; print('null')")
            fresh = wait_fresh_odometry()
            x, y, yaw = fresh["pose"]
            position_error = hypot(x - truth.x_m, y - truth.y_m)
            yaw_error = abs(yaw - truth.yaw_rad)
            covariance = fresh["covariance"]
            assert fresh["quality"] == "wheel_only" and fresh["forward_mps"] is not None, fresh
            assert truth.x_m > 0.035 and truth.yaw_rad > 0.45, truth
            assert position_error < 0.02 and yaw_error < 0.12, (position_error, yaw_error)
            assert len(covariance) == 25 and all(isfinite(value) for value in covariance), covariance
            assert all(covariance[i * 5 + i] >= 0 for i in range(5)), covariance
            assert all(covariance[i * 5 + j] == covariance[j * 5 + i]
                       for i in range(5) for j in range(i)), covariance

            observe.shield.mute_encoders(_ENCODER_REQUESTS[:1])
            sleep(0.30)
            stale = sample()
            assert stale["quality"] == "stale" and stale["forward_mps"] is None, stale
            assert stale["wheel_age_us"] > 80000, stale
            assert sample()["time_us"] == stale["time_us"], "stale encoders advanced the estimate"
            assert sample("print(native_core.encoders()[1][2])") > stale["wheel_sequences"][1]

            observe.shield.mute_encoders(())
            recovered = wait_fresh_odometry()
            assert recovered["time_us"] > stale["time_us"], recovered
            assert hypot(recovered["pose"][0] - stale["pose"][0],
                         recovered["pose"][1] - stale["pose"][1]) < 0.003, recovered
            elapsed, before_cpu, after_cpu, free_stack = sample("""import time, gc
start = time.ticks_ms()
before = native_odom.read()['time_us']
before_cpu = native_core.health().get('odometry_cpu_us')
while time.ticks_diff(time.ticks_ms(), start) < 400:
    garbage = [bytearray(512) for _ in range(16)]
    gc.collect()
after = native_core.health()
print(json.dumps([native_odom.read()['time_us'] - before, before_cpu,
                  after.get('odometry_cpu_us'), after.get('min_odometry_stack_bytes')]))
""")
            assert elapsed >= 250000, elapsed
            report["odometry"] = {
                "position_error_m": position_error, "yaw_error_rad": yaw_error,
                "stale_age_us": stale["wheel_age_us"], "right_progressed_while_left_silent": True,
                "forward_encoder_rollover": ["left", "right"], "reverse_encoder_rollover": ["left"],
                "recovered": True,
                "advance_during_compute_and_gc_us": elapsed,
            }
            if before_cpu is not None:
                cpu_us = (after_cpu - before_cpu) % (1 << 32)
                assert cpu_us > 0 and free_stack > 0, (cpu_us, free_stack)
                report["odometry"].update(cpu_during_workload_us=cpu_us, min_stack_bytes=free_stack)
            if "kernel_calls" in recovered:
                assert recovered["kernel_calls"] > 0 and recovered["max_kernel_elapsed_cycles"] > 0
                assert recovered["kernel_cpu_mhz"] > 0
                report["odometry"].update((key, recovered[key]) for key in
                                          ("kernel_calls", "max_kernel_elapsed_cycles", "kernel_cpu_mhz"))
            _admitted_pair_freshness(console, observe.shield, report["odometry"])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--qemu", required=True)
    parser.add_argument("--flash", required=True, type=Path)
    parser.add_argument("--elf", required=True, type=Path)
    parser.add_argument("--placement", choices=("S1", "S2", "S3"))
    args = parser.parse_args()
    report = {"passed": False}
    try:
        qemu = shutil.which(args.qemu)
        if qemu is None or args.flash.stat().st_size != _FLASH_SIZE:
            raise ValueError("the witness requires Espressif QEMU and an 8 MiB emulated image")
        qemu = str(Path(qemu).resolve())
        report["qemu_version"] = subprocess.check_output(
            [qemu, "--version"], text=True, timeout=5,
        ).splitlines()[0]
        report["flash_sha256"] = hashlib.sha256(args.flash.read_bytes()).hexdigest()
        addresses = [word_symbol_address(args.elf, symbol) for symbol in _SYMBOLS]
        with TemporaryDirectory(prefix="mbot-motion-") as work:
            cases = [
                (host_cases, {"placement": args.placement}),
                (stall_case, {}),
                (python_case, {"check_snapshot": bool(args.placement)}),
            ]
            if args.placement:
                cases.append((odometry_case, {}))
            for test, options in cases:
                directory = Path(work) / test.__name__
                directory.mkdir()
                shutil.copyfile(args.flash, directory / "flash.bin")
                test(qemu, directory, addresses, report, **options)
        report["source_image_unchanged"] = hashlib.sha256(args.flash.read_bytes()).hexdigest() == report["flash_sha256"]
        if not report["source_image_unchanged"]:
            raise RuntimeError("the managed motion witness changed its source flash")
        report["passed"] = True
    except (AssertionError, OSError, RuntimeError, ValueError, subprocess.SubprocessError) as error:
        report["error"] = str(error) or type(error).__name__
    print(json.dumps(report, indent=2))
    return 0 if report["passed"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
