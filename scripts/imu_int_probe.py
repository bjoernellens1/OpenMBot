#!/usr/bin/env python3
"""IMU INT pin probe and wake-on-motion self-test over USB (needs a robot in Link maintenance, not driving).

    python scripts/imu_int_probe.py [--device /dev/ttyUSB0] [--skip-wom] [--tap-seconds 5]

Part 1 pauses the IMU task and, for several INT_PIN_CFG (0x37) polarity/latch settings with INT_ENABLE
(0x38) data-ready off and on, prints native_core.expander_inputs() = (p0_58, p1_58, p0_5b, p1_5b). A bit
that follows the data-ready state (and the latch/polarity) is the INT pin. Pin configuration is not
changed; only the IMU registers are written, and the IMU task reconfigures the chip when released.
Part 2 enables wake-on-motion through the normal IMU task, asks you to tap the robot and reports
native_core.motion_event() changes. Each part is one snippet: robot_repl.run() resets the robot after it.
"""
import argparse
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from robot_repl import run  # noqa: E402

PIN_SNIPPET = """
import native_core, time
nc = native_core
print("hold", nc.imu_hold(True))
def rd(r):
    v = nc.imu_reg(r)
    return v[0] if v else None
for cfg in (0x00, 0x80, 0x20, 0xA0, 0x40, 0xC0):
    for en in (0x00, 0x01):
        nc.imu_reg_write(0x37, cfg)
        nc.imu_reg_write(0x38, en)
        time.sleep_ms(60)
        inputs = nc.expander_inputs()
        st = rd(0x3A)
        print("cfg=%02x en=%02x int_status=%s inputs=%s" % (cfg, en, st, inputs))
nc.imu_reg_write(0x37, 0x00)
nc.imu_reg_write(0x38, 0x00)
nc.imu_hold(False)
print("done")
"""

WOM_SNIPPET = """
import native_core, time
nc = native_core
time.sleep_ms(500)
print("threshold_mg", nc.wom_threshold(%(mg)d))
time.sleep_ms(300)
last = nc.motion_event()
print("start", last)
for i in range(%(steps)d):
    time.sleep_ms(100)
    now = nc.motion_event()
    if now[0] != last[0]:
        print("event t=%%dms count=%%d axes=%%d" %% (i * 100, now[0], now[2]))
        last = now
print("final", nc.motion_event(), nc.health().get("imu_wom_count"), nc.health().get("imu_wom_last_ms_ago"))
"""


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--device", default="/dev/ttyUSB0")
    ap.add_argument("--skip-wom", action="store_true")
    ap.add_argument("--tap-seconds", type=float, default=5.0)
    ap.add_argument("--mg", type=int, default=50, help="WOM threshold for the self-test")
    args = ap.parse_args(argv)
    out, err = run(args.device, PIN_SNIPPET, 60)
    sys.stdout.write(out + err)
    if not args.skip_wom:
        input("Press Enter, then tap the robot within %.0f s... " % args.tap_seconds)
        code = WOM_SNIPPET % {"mg": args.mg, "steps": int(args.tap_seconds * 10)}
        out, err = run(args.device, code, 30 + args.tap_seconds)
        sys.stdout.write(out + err)
    return 0


if __name__ == "__main__":
    sys.exit(main())
