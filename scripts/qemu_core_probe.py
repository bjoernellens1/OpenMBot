"""Native Core acquisition, workload and isolation checks in QEMU."""

import json
import math
import struct
from concurrent.futures import ThreadPoolExecutor
from contextlib import ExitStack
from select import select
from threading import Event
from time import monotonic, sleep

from openmbot import link
from openmbot.sim import Robot, Room
from openmbot.virtual_mbuild import Mbot2Peer, _pack_7bit_u32
from scripts.probe_link_qemu import Probe, enter_maintenance, reconnect, run_traffic
from scripts.qemu_console import read_console, read_program, send_program


STARTUP_FAILURE = "core-startup-failure"
UART2_REPLY_BUDGET = 256
OVER_BUDGET_BATTERY_PERCENT = 73
SONAR_COMPATIBILITY_CASES = (
    ("minimum", 3.0, 0.030),
    ("tie_below", 3.35, 0.034),
    ("tie_above", 3.45, 0.034),
    ("second_tie_below", 3.55, 0.036),
    ("second_tie_above", 3.65, 0.036),
    ("below_minimum", 2.99, None),
    ("upper_clamp", 299.97, 2.999),
    ("no_echo", 300.0, None),
)


def sonar_reply(request, centimetres):
    bits, = struct.unpack("<I", struct.pack("<f", centimetres))
    body = request[1:-2] + _pack_7bit_u32(bits)
    return b"\xf0" + body + bytes((sum(body) & 0x7f, 0xf7))


def check_sonar_compatibility(report, read):
    actual = report["sonar_compatibility"] = {}
    for label, centimetres, _ in SONAR_COMPATIBILITY_CASES:
        actual[label] = read(centimetres)["range_m"]
    differences = {label: {"got": actual[label], "expected": expected}
                   for label, _, expected in SONAR_COMPATIBILITY_CASES if actual[label] != expected}
    if differences:
        raise RuntimeError(f"sonar range differed from the ESP32 Python Link fixture: {differences}")


def _raw(console, program, stage):
    send_program(console, program)
    return json.loads(read_program(console, stage))


def _enter_raw(console):
    console.sendall(b"\x01")
    read_console(console, b"CTRL-B to exit\r\n>", "raw REPL entry")


def _workload(console, label, workload, expected):
    result = _raw(console, f"""import gc, time, native_core
before = native_core.battery()
start = time.ticks_us()
{workload}
after = native_core.battery()
end = time.ticks_us()
print([before[2], after[2], time.ticks_diff(time.ticks_add(0, after[1]), start),
       time.ticks_diff(end, start), after[0]])
""", label)
    before, after, offset_us, duration_us, permille = result
    if not (after > before and 0 < offset_us <= duration_us and permille == expected):
        raise RuntimeError(f"native battery did not advance during {label}: {result}")
    return {"start_seq": before, "end_seq": after, "receipt_offset_us": offset_us,
            "duration_us": duration_us}


def _check_profile(health, pings):
    if "uart2_read_wait_us" not in health:
        return
    ages = health["sensor_age_ms"]
    validity = health["sensor_validity"]
    if not (len(ages) == 4 and 0 <= validity <= 255
            and all((age is None and (validity >> (2 * index)) & 3 == 0)
                    or (age is not None and 0 <= age < 65535)
                    for index, age in enumerate(ages))
            and 0 < health["uart2_read_wait_us"] <= health["transaction_us"]
            and 0 < health["max_uart2_read_wait_us"] <= health["max_transaction_us"]
            and health["link_dispatches"] >= pings
            and 0 < health["max_link_dispatch_us"] <= health["link_dispatch_us"]):
        raise RuntimeError(f"inconsistent native runtime profile: {health}")
    for service in ("acquisition", "link", "vm", "control", "recorder", "odometry"):
        cpu = health.get(f"{service}_cpu_us")
        stack = health.get(f"min_{service}_stack_bytes")
        if (service in ("acquisition", "link", "vm") or cpu is not None) and not (cpu and stack):
            raise RuntimeError(f"missing runtime or stack profile for {service}: {health}")


def run_core(console, bus, uart_path, report, pings, read_query, requests):
    """Use the same UART2 frame and Link traffic helpers as the reference witness."""
    stop = Event()
    robot = Robot(room=Room(max_x_m=1.5))
    shield = Mbot2Peer(robot)
    zero_shield = Mbot2Peer(robot, battery_percent=0)
    tagged_shield = Mbot2Peer(robot, battery_percent=OVER_BUDGET_BATTERY_PERCENT)
    no_echo = Mbot2Peer(Robot(room=Room(max_x_m=4)))
    late_shield = Mbot2Peer(robot, encoder_offset_deg=7200)
    battery, left, right, sonar = requests
    counts = dict.fromkeys(requests, 0)
    mode = "unpowered"
    late_replies = 0
    split_replies = 0
    over_budget_replies = 0
    sonar_override = None

    def serve():
        nonlocal late_replies, split_replies, over_budget_replies
        delayed = b""
        while not stop.is_set():
            if not select((bus,), (), (), 0.1)[0]:
                continue
            current = mode
            request = read_query(bus)
            if request not in counts:
                raise RuntimeError("native acquisition issued an unknown request")
            counts[request] += 1
            if current == "unpowered" or (request == battery and current == "silent"):
                continue
            if request == battery and current == "at_rx_budget":
                frame = zero_shield.feed(request)
                bus.sendall(b"\xff" * (UART2_REPLY_BUDGET - len(frame)) + frame)
                continue
            if request == battery and current == "over_rx_budget":
                frame = tagged_shield.feed(request)
                bus.sendall(b"\xff" * (UART2_REPLY_BUDGET + 1 - len(frame)) + frame)
                over_budget_replies += 1
                continue
            override = sonar_override
            if request == sonar and override is not None:
                frame, sent, repeated = override
                bus.sendall(frame)
                if sent.is_set():
                    repeated.set()
                else:
                    sent.set()
                continue
            if request == left and current == "late_left":
                delayed = late_shield.feed(request)
                bus.sendall(delayed[:-1])
                continue
            if request == right and delayed:
                # The right query sees the late terminator and a complete
                # left frame with the same address and command.
                bus.sendall(delayed[-1:] + delayed)
                delayed = b""
                late_replies += 1
            peer = zero_shield if current == "zero" else no_echo if current == "no_echo" else shield
            reply = bytearray(peer.feed(request))
            if not reply:
                raise RuntimeError("fixture could not answer a native acquisition request")
            if request == left and current == "split_left":
                bus.sendall(reply[:-1])
                sleep(0.002)
                bus.sendall(reply[-1:])
                split_replies += 1
                continue
            if request == battery and current == "corrupt":
                reply[-2] ^= 1
            bus.sendall(reply)

    def await_sample(console, expression, condition, label):
        deadline = monotonic() + 4
        while monotonic() < deadline:
            value = _raw(console, f"import json, native_core; print(json.dumps({expression}))", label)
            if condition(value):
                return value
            sleep(0.06)
        raise RuntimeError(f"native state did not reach {label}: {value}")

    def snapshot(console, condition, label):
        return await_sample(console, "native_core.battery()", condition, label)

    def await_link_battery(probe, percent, label):
        deadline = monotonic() + 4
        while monotonic() < deadline:
            battery_state = probe.battery_state()
            if battery_state["battery_percent"] == percent:
                return battery_state
            sleep(0.05)
        raise RuntimeError(f"Link did not report {label}: {battery_state}")

    report.update(uart=2, correlated_pings=0, socket_reconnections=[], workloads={})
    with ThreadPoolExecutor(max_workers=1) as pool, ExitStack() as connections:
        peer = pool.submit(serve)
        try:
            probe = Probe(console)
            probe.wait_for(link.STARTUP_DELIMITERS)
            probe.hello()
            unpowered = (probe.battery_state()["battery_percent"],
                         probe.encoder_state()["left_encoder_rad"],
                         probe.encoder_state()["right_encoder_rad"],
                         probe.range_state()["range_m"])
            if any(value is not None for value in unpowered):
                raise RuntimeError(f"unpowered devices reported valid readings: {unpowered}")
            report["unpowered_values"] = unpowered
            mode = "normal"
            first_recovery = counts.copy()
            deadline = monotonic() + 5
            while any(counts[request] - first_recovery[request] < 2 for request in requests):
                if peer.done():
                    peer.result()
                if monotonic() >= deadline:
                    raise RuntimeError("native UART2 service failed to schedule all four queries")
                sleep(0.02)

            run_traffic(probe, pings, report, wait_for_startup=False)
            sensors = link.BATTERY_STATE | link.ENCODER_STATE | link.RANGE_STATE
            if (probe.capabilities & sensors) != sensors:
                raise RuntimeError("Link is missing a native sensor capability")
            encoders = report["encoder_state"]
            values = (report["battery_state"]["battery_percent"], encoders["left_encoder_rad"],
                      encoders["right_encoder_rad"], report["range_state"]["range_m"])
            if values != (48, 0.0, 0.0, 1.5):
                raise RuntimeError(f"native Link data differed from the mBuild fixture: {values}")
            probe.wire.sendall(b"\0" + b"\x7f" * 512 + b"\0")
            sleep(0.1)
            probe.ping(b"resync after overlong")
            report["overlong_frame_recovered"] = True

            mode = "at_rx_budget"
            at_budget = await_link_battery(probe, 0, "the zero battery reply at the UART2 byte limit")

            mode = "over_rx_budget"
            robot.drive(0.0, math.pi / 6, 1.0)
            deadline = monotonic() + 4
            while monotonic() < deadline:
                rejected = probe.battery_state()
                if rejected["battery_percent"] == OVER_BUDGET_BATTERY_PERCENT:
                    raise RuntimeError("Link admitted a valid battery frame beyond the UART2 byte limit")
                wheels = probe.encoder_state()
                angles = wheels["left_encoder_rad"], wheels["right_encoder_rad"]
                if (rejected["battery_percent"] is None and over_budget_replies >= 2
                        and angles == (-math.pi / 3, math.pi / 3)):
                    break
                sleep(0.05)
            else:
                raise RuntimeError("Link did not report battery unavailability and encoder progress during UART2 noise")
            probe.ping(b"UART2 receive budget")
            mode = "normal"
            robot.drive(0.0, -math.pi / 6, 1.0)
            rx_recovered = await_link_battery(probe, 48, "the recovered battery after UART2 noise")
            report["uart2_receive_budget"] = {
                "at_limit": at_budget, "beyond_limit": rejected, "encoders_during_noise": wheels,
                "over_budget_replies_sent": over_budget_replies,
                "ping_during_noise": True, "recovered": rx_recovered,
            }

            robot.drive(0.0, math.pi / 6, 1.0)
            deadline = monotonic() + 4
            while monotonic() < deadline:
                turning = probe.encoder_state()
                if (turning["left_encoder_rad"], turning["right_encoder_rad"]) == (-math.pi / 3, math.pi / 3):
                    break
            else:
                raise RuntimeError(f"Link did not preserve signed encoder values: {turning}")
            if probe.range_state()["range_m"] is None:
                raise RuntimeError("Link lost the valid sonar echo")
            report["signed_encoder_link"] = turning
            robot.drive(0.0, -math.pi / 6, 1.0)

            def read_sonar_case(centimetres):
                nonlocal sonar_override
                repeated = Event()
                sonar_override = sonar_reply(sonar, centimetres), Event(), repeated
                # The next sonar request proves the prior reply has had its
                # transaction window, including when a bad sample was rejected.
                if not repeated.wait(2):
                    raise RuntimeError("no repeated UART2 sonar request for the compatibility check")
                return probe.range_state()

            try:
                check_sonar_compatibility(report, read_sonar_case)
            finally:
                sonar_override = None

            connections.callback(console.close)
            for attempt in range(20):
                probe = reconnect(probe, connections, str(uart_path), report, partial=attempt % 2 == 0)
            enter_maintenance(probe, report)
            console = probe.wire
            _enter_raw(console)
            _raw(console, """import json, machine, native_core
try:
 machine.UART(2)
except ValueError:
 print("true")
else:
 raise RuntimeError("VM opened native UART2")
""", "native UART2 reservation")
            report["workloads"]["python_compute"] = _workload(console, "Python compute", """n = 0
while time.ticks_diff(time.ticks_us(), start) < 800000:
 n = (n * 17 + 3) & 65535""", 480)
            report["workloads"]["garbage_collection"] = _workload(console, "Python allocation and GC", """
while time.ticks_diff(time.ticks_us(), start) < 800000:
 values = [bytearray(512) for _ in range(40)]
 gc.collect()""", 480)
            hold, odometry_hold = _raw(console, """import json, native_timer_latch
try:
 import native_odom
except ImportError:
 native_odom = None
hits = []
odom_hits = []
for _ in range(3):
 before = native_core.battery()[2]
 start, end, _, _, _, _ = native_timer_latch.hold(350)
 value, receipt, after, _ = native_core.battery()
 if after > before and value == 480 and start <= receipt <= end:
  hits.append([before, after, receipt - start, end - start])
 if native_odom:
  estimate = native_odom.read()
  if estimate and start <= estimate['time_us'] <= end:
   odom_hits.append(estimate['time_us'] - start)
print(json.dumps([hits, odom_hits if native_odom else None]))
""", "scheduler hold")
            if not hold:
                raise RuntimeError("no native acquisition completed while MicroPython's scheduler was locked")
            report["workloads"]["scheduler_hold"] = hold
            if odometry_hold is not None:
                if not odometry_hold:
                    raise RuntimeError("no odometry estimate was published during the scheduler hold")
                report["odometry_scheduler_hold_us"] = odometry_hold
            before = snapshot(console, lambda s: s[0] == 480, "fresh")
            active_wheels = await_sample(console, "native_core.encoders()",
                                          lambda pair: all(w[3] == "fresh" for w in pair),
                                          "encoders before battery faults")
            mode = "corrupt"
            corrupt = snapshot(console, lambda s: s[3] == "stale", "corrupt response")
            if corrupt[0] is not None or corrupt[2] < before[2]:
                raise RuntimeError("corrupt response produced a valid battery")
            mode = "silent"
            sleep(0.65)
            silent = snapshot(console, lambda s: s[3] == "stale", "silent shield")
            if silent != corrupt:
                raise RuntimeError("silence changed the last valid battery state")
            wheel_progress = await_sample(
                console, "native_core.encoders()",
                lambda pair: all(w[3] == "fresh" and w[2] > before[2]
                                 for w, before in zip(pair, active_wheels)),
                "encoders progressing while the battery shield is silent",
            )
            mode = "zero"
            recovered = snapshot(console, lambda s: s[0] == 0, "valid zero percent")
            if recovered[1] <= corrupt[1] or recovered[2] <= corrupt[2]:
                raise RuntimeError("zero battery did not advance the receipt and sequence")
            report["fault_checks"] = {"before": before, "corrupt": corrupt, "silent": silent,
                                      "recovered_zero": recovered,
                                      "encoders_during_battery_silence": wheel_progress}
            mode = "normal"
            initial = await_sample(console, "native_core.encoders()",
                                   lambda pair: all(w[3] == "fresh" for w in pair), "both encoders")
            profile_before = _raw(console, "print(json.dumps(native_core.health()))",
                                  "profile before late terminators")
            late_start = late_replies
            mode = "late_left"
            stale_pair = await_sample(console, "native_core.encoders()",
                                      lambda pair: pair[0][3] == "stale", "left encoder timeout")
            robot.drive(0.0, math.pi / 6, 1.0)
            isolated = await_sample(
                console, "native_core.encoders()",
                lambda pair: pair[1][4] == 60 and pair[1][2] > stale_pair[1][2] + 2
                and late_replies > late_start,
                "right encoder progressing past late left replies",
            )
            if isolated[0] != stale_pair[0] or isolated[0][0] is not None:
                raise RuntimeError("a late left reply changed the left snapshot")
            if not math.isclose(isolated[1][0], math.pi / 3, abs_tol=1e-6):
                raise RuntimeError("right encoder was not normalized to forward-positive radians")

            partial_deadlines = {}
            if "deadline_misses" in profile_before:
                profile_after = _raw(console, "print(json.dumps(native_core.health()))",
                                     "profile during late terminators")
                field = "partial_reply_deadline_misses"
                delta = (profile_after.get(field, 0) - profile_before.get(field, 0)) & 0xFFFFFFFF
                total = (profile_after["deadline_misses"] - profile_before["deadline_misses"]) & 0xFFFFFFFF
                if not 0 < delta <= total:
                    raise RuntimeError(f"no matching partial reply reached its deadline: {delta} of {total}")
                partial_deadlines = {"partial_reply_deadline_misses_during_injection": delta}
            injected_replies = late_replies - late_start
            mode = "split_left"
            recovered_pair = await_sample(console, "native_core.encoders()",
                                          lambda pair: split_replies > 0 and pair[0][4] == -60,
                                          "left encoder recovery with a split reply")
            if recovered_pair[0][2] <= stale_pair[0][2]:
                raise RuntimeError("a fresh left encoder frame failed to advance its sequence")
            mode = "no_echo"
            empty = await_sample(console, "native_core.sonar()",
                                 lambda s: s[3] == "unavailable" and s[1] is not None,
                                 "sonar no echo")
            mode = "normal"
            ranged = await_sample(console, "native_core.sonar()", lambda s: s[3] == "fresh",
                                  "sonar echo recovery")
            if empty[0] is not None or ranged[2] <= empty[2]:
                raise RuntimeError("sonar no-echo and valid observations were conflated")
            if not math.isclose(ranged[0], ranged[4] / 1000, abs_tol=1e-6):
                raise RuntimeError("sonar range was not normalized to metres")
            report["acquisition_isolation"] = {
                "encoders_at_rest": initial,
                "left_missing_right_progressed": isolated,
                "left_recovered": recovered_pair,
                "late_left_frames_sent": injected_replies,
                "split_left_frames_sent": split_replies,
                **partial_deadlines,
                "no_echo": empty,
                "echo_recovered": ranged,
            }
            before_reset = _raw(console, "print(native_core.battery()[2])", "read sequence before soft reset")
            console.sendall(b"\x02")
            read_console(console, b">>> ", "friendly REPL")
            console.sendall(b"\x04")
            boot = read_console(console, b">>> ", "soft reset")
            if f"RuntimeError: {STARTUP_FAILURE}".encode() not in boot:
                raise RuntimeError("soft reset failed to run the intentionally broken startup")
            _enter_raw(console)
            after_reset = snapshot(console, lambda s: s[2] > before_reset, "progress after soft reset")
            report["soft_reset"] = {"before": before_reset, "after": after_reset[2],
                                    "startup_exception_seen": True}
            report["health"] = _raw(console, "import json; print(json.dumps(native_core.health()))", "health")
            if any(report["health"][k] != v for k, v in
                   (("startup_error", 0), ("acquisition_core", 0), ("vm_core", 1))):
                raise RuntimeError("Core initialization or CPU placement differs from S1")
            if report["health"].get("rx_budget_exhausted") == 0:
                raise RuntimeError("UART2 noise did not exercise the receive budget")
            _check_profile(report["health"], pings)
        finally:
            stop.set()
            peer.result(timeout=3)
    report["uart2_transactions"] = {request.hex(): counts[request] for request in requests}
