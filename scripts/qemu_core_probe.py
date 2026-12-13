"""C1 workload and failure checks for a native Core QEMU guest."""

import json
from concurrent.futures import ThreadPoolExecutor
from contextlib import ExitStack
from select import select
from threading import Event
from time import monotonic, sleep

from openmbot import link
from openmbot.sim import Robot
from openmbot.virtual_mbuild import StarterShield
from scripts.probe_link_qemu import Probe, enter_maintenance, reconnect, run_traffic
from scripts.qemu_console import read_console, read_program, send_program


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


def run_core(console, bus, uart_path, report, pings, reply_battery):
    """Use the same UART2 frame and Link traffic helpers as the reference witness."""
    stop = Event()
    shield = StarterShield(Robot())
    zero_shield = StarterShield(Robot(), battery_percent=0)
    mode = "normal"
    transactions = 0

    def serve():
        nonlocal transactions
        while not stop.is_set():
            if not select((bus,), (), (), 0.1)[0]:
                continue
            # The next transaction may already have started when a mode changes.
            current = mode
            peer = zero_shield if current == "zero" else shield
            reply_battery(bus, peer, silent=current == "silent",
                          corrupt_checksum=current == "corrupt")
            transactions += 1

    def snapshot(console, condition, label):
        deadline = monotonic() + 4
        while monotonic() < deadline:
            value = _raw(console, "import json, native_core; print(json.dumps(native_core.battery()))", label)
            if condition(value):
                return value
            sleep(0.06)
        raise RuntimeError(f"native battery did not reach {label}: {value}")

    report.update(uart=2, correlated_pings=0, socket_reconnections=[], workloads={})
    with ThreadPoolExecutor(max_workers=1) as pool, ExitStack() as connections:
        peer = pool.submit(serve)
        try:
            probe = Probe(console)
            probe.wait_for(link.STARTUP_DELIMITERS)
            deadline = monotonic() + 5
            while transactions < 2:
                if peer.done():
                    peer.result()
                if monotonic() >= deadline:
                    raise RuntimeError("native UART2 service failed to send the first two requests")
                sleep(0.02)

            run_traffic(probe, pings, report, wait_for_startup=False)
            sensors = link.BATTERY_STATE | link.ENCODER_STATE | link.RANGE_STATE
            if (probe.capabilities & sensors) != link.BATTERY_STATE:
                raise RuntimeError("C1 Link advertised an unexpected sensor")
            if report["battery_state"]["battery_percent"] != 48:
                raise RuntimeError("native cached battery differed from the mBuild fixture")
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
            hold = _raw(console, """import json, native_timer_latch
hits = []
for _ in range(3):
 before = native_core.battery()[2]
 start, end, _, _, _, _ = native_timer_latch.hold(350)
 value, receipt, after, _ = native_core.battery()
 if after > before and value == 480 and start <= receipt <= end:
  hits.append([before, after, receipt - start, end - start])
print(json.dumps(hits))
""", "scheduler hold")
            if not hold:
                raise RuntimeError("no native acquisition completed while MicroPython's scheduler was locked")
            report["workloads"]["scheduler_hold"] = hold
            before = snapshot(console, lambda s: s[0] == 480, "fresh")
            mode = "corrupt"
            corrupt = snapshot(console, lambda s: s[3] == "stale", "corrupt response")
            if corrupt[0] is not None or corrupt[2] < before[2]:
                raise RuntimeError("corrupt response produced a valid battery")
            mode = "silent"
            sleep(0.65)
            silent = snapshot(console, lambda s: s[3] == "stale", "silent shield")
            if silent != corrupt:
                raise RuntimeError("silence changed the last valid battery state")
            mode = "zero"
            recovered = snapshot(console, lambda s: s[0] == 0, "valid zero percent")
            if recovered[1] <= corrupt[1] or recovered[2] <= corrupt[2]:
                raise RuntimeError("zero battery did not advance the receipt and sequence")
            report["fault_checks"] = {"before": before, "corrupt": corrupt, "silent": silent,
                                      "recovered_zero": recovered}
            before_reset = _raw(console, """with open('main.py', 'w') as f:
 f.write("raise RuntimeError('core-startup-failure')\\n")
print(native_core.battery()[2])
""", "stage failed startup")
            console.sendall(b"\x02")
            read_console(console, b">>> ", "friendly REPL")
            console.sendall(b"\x04")
            boot = read_console(console, b">>> ", "soft reset")
            if b"RuntimeError: core-startup-failure" not in boot:
                raise RuntimeError("soft reset failed to run the intentionally broken startup")
            _enter_raw(console)
            after_reset = snapshot(console, lambda s: s[2] > before_reset, "progress after soft reset")
            report["soft_reset"] = {"before": before_reset, "after": after_reset[2],
                                    "startup_exception_seen": True}
            report["health"] = _raw(console, "import json; print(json.dumps(native_core.health()))", "health")
            if any(report["health"][k] != v for k, v in
                   (("startup_error", 0), ("acquisition_core", 0), ("vm_core", 1))):
                raise RuntimeError("Core initialization or CPU placement differs from S1")
        finally:
            stop.set()
            peer.result(timeout=3)
    report["uart2_transactions"] = transactions
