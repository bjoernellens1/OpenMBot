#!/usr/bin/env python3
"""Hardware probe for the full reset, peripheral power and shield recovery work (docs/POWER.md).

    python3 scripts/peripheral_probe.py plan
    python3 scripts/peripheral_probe.py snapshot --label before --out DIR [--device /dev/ttyUSB0]
    python3 scripts/peripheral_probe.py step reset:imu --out DIR
    python3 scripts/peripheral_probe.py step periph:sonar:off --out DIR
    python3 scripts/peripheral_probe.py step reset:full --out DIR
    python3 scripts/peripheral_probe.py find-power-switch            # dry run: only lists what it would toggle
    python3 scripts/peripheral_probe.py find-power-switch --execute  # toggles those pins, 300 ms high then low
    python3 scripts/peripheral_probe.py diff DIR

Every command that touches the robot runs MicroPython over USB through scripts/robot_repl.py (Link MAINTENANCE,
raw-paste REPL, the robot resets afterwards), so the robot must be disarmed and nobody may be driving it.
`plan` and `diff` never connect.

`snapshot` is read-only. It records: the shield state and its inputs (native_core.shield_state), which mBuild modules
answer (sonar, colour), the battery mV trend (there is no current sensor; the mV trend and any droop after a step is
the power proxy), encoder sequence advance (shield liveness), the IMU WHO_AM_I and the gyro noise (standard deviation
of 60 raw reads), the chassis-rail sense candidates GPIO32 and GPIO33 (16-sample ADC1 means) and the state of every
peripheral. `step` takes a snapshot, performs one reset step or one peripheral switch, waits for it to settle, takes
a second snapshot and prints the differences. Steps: reset:<motors_stop|mbuild|motors_engage|imu|expander_58|
expander_5b|lcd|audio|mic_adc|radio> (one step of the full reset on its own; 'radio' stops Wi-Fi and Bluetooth, so
use USB), reset:full (system_reset(3), the robot restarts, the second snapshot is taken after it came back) and
periph:<name>:<on|off|auto>.

`find-power-switch` looks for an undiscovered software switch for the shield or the mBuild supply. Candidates: every ESP32
GPIO that can be driven and is not used by the firmware or a strapping or flash pin, and the unused AW9523B pin
0x5B P1_7. Each one is driven high for --hold-ms (default 300), then low for the same time, then released to an input,
and after each phase the script checks whether the shield (encoders advance) or the mBuild modules (sonar, colour)
went away. It is a dry run unless --execute is given; the dry run lists exactly what would be toggled. Excluded and why
is printed in both modes.
"""
import argparse
import ast
import json
import statistics
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))

MARK = "PHP1 "

STEPS = ("motors_stop", "mbuild", "motors_engage", "imu", "expander_58", "expander_5b", "lcd", "audio", "mic_adc",
         "radio")
PERIPHERALS = ("lcd_backlight", "lcd_panel", "leds", "imu", "sonar", "color", "audio", "mic", "bluetooth", "wifi", "cpu")
PERIPH_MODES = ("on", "off", "auto")

# Every ESP32 GPIO with the reason it is not toggled, or None when it is a candidate. Output-capable pins only: 34..39
# are input-only and cannot switch anything.
GPIO_REASON = {
    0: "strapping pin (boot mode)",
    1: "UART0 tx (USB Link)",
    2: "strapping pin, LCD MOSI",
    3: "UART0 rx (USB Link)",
    4: "LCD SCLK",
    5: None,
    6: "flash", 7: "flash", 8: "flash", 9: "flash", 10: "flash", 11: "flash",
    12: "strapping pin (flash voltage), LCD CS",
    13: "I2S BCK (audio)",
    14: "I2S WS (audio)",
    15: "strapping pin, mBuild UART2 rx",
    16: "PSRAM (SPIRAM variant)",
    17: "PSRAM (SPIRAM variant)",
    18: "I2C SCL (expanders, IMU)",
    19: "I2C SDA (expanders, IMU)",
    21: "mBuild UART2 tx",
    22: None,
    23: None,
    25: None,
    26: "LCD MISO park",
    27: None,
    32: None,
    33: None,
    34: "input only", 35: "input only (microphone)", 36: "input only", 37: "input only", 38: "input only", 39: "input only",
}
# The unused AW9523B pins. 0x58 has none (channels 0-11 and 14 are the LED rail, 12/13/15 the LCD); 0x5B channel 15
# (P1_7) is the one pin the LED mapping leaves out (firmware/core/drivers/board_io.c).
AW_CANDIDATES = ((0x5B, 15),)
# ADC1 pins sampled as chassis-rail sense candidates.
SENSE_PINS = (32, 33)


def gpio_candidates():
    """GPIOs the power-switch search drives, in order."""
    return [pin for pin in sorted(GPIO_REASON) if GPIO_REASON[pin] is None]


def gpio_excluded():
    return [(pin, GPIO_REASON[pin]) for pin in sorted(GPIO_REASON) if GPIO_REASON[pin] is not None]


def plan_text(execute=False, hold_ms=300):
    """What find-power-switch toggles, exactly (printed in dry-run and before executing)."""
    lines = ["find-power-switch %s" % ("WILL TOGGLE" if execute else "would toggle (dry run, nothing is driven)")]
    for pin in gpio_candidates():
        lines.append("  GPIO%-2d  output high %d ms, output low %d ms, then input (machine.Pin)" % (pin, hold_ms, hold_ms))
    for addr, channel in AW_CANDIDATES:
        lines.append("  AW9523B 0x%02X channel %d (P%d_%d)  output high %d ms, low %d ms, then input"
                     % (addr, channel, channel // 8, channel % 8, hold_ms, hold_ms))
    lines.append("not toggled:")
    for pin, why in gpio_excluded():
        lines.append("  GPIO%-2d  %s" % (pin, why))
    lines.append("  AW9523B 0x58 all channels (LED rail and LCD D/C, RESET, backlight)")
    lines.append("  AW9523B 0x5B channels 0-14 (LED sinks)")
    return "\n".join(lines)


# ---------------------------------------------------------------------------------------------
# Device side: MicroPython snippets (the prelude also runs under CPython with a stub native_core in the tests).
# ---------------------------------------------------------------------------------------------
PRELUDE = r'''
import time
import native_core as nc
try:
    import json
except ImportError:
    json = None
tms = time.ticks_ms
def emit(obj):
    print('PHP1 ' + (json.dumps(obj) if json else repr(obj)))
def safe(fn, *a):
    try:
        return fn(*a)
    except Exception as e:
        return {'error': repr(e)}
def seq_of(sample):
    try:
        return sample[2]
    except Exception:
        return None
def alive_probe(window_ms=400):
    """Shield liveness: do the encoder sequences advance, are the mBuild modules still answering."""
    a = nc.encoders()
    s0 = [seq_of(a[0]), seq_of(a[1])]
    time.sleep_ms(window_ms)
    b = nc.encoders()
    s1 = [seq_of(b[0]), seq_of(b[1])]
    adv = [None if x is None or y is None else y - x for x, y in zip(s0, s1)]
    mods = safe(nc.modules)
    son = safe(nc.sonar)
    col = safe(nc.color_sensor)
    bat = nc.battery()
    return {'encoder_adv': adv, 'shield_alive': bool(adv[0] and adv[0] > 0),
            'modules': sorted(mods.keys()) if isinstance(mods, dict) else mods,
            'sonar_validity': son[3] if isinstance(son, tuple) and len(son) > 3 else None,
            'color_ok': bool(col) if not isinstance(col, dict) else None,
            'battery_mv': bat[0], 'battery_validity': bat[3]}
def gyro_noise(n=60):
    out = {'who': None, 'std': None}
    if not nc.imu_hold(True):
        out['error'] = 'imu_hold failed'
        return out
    try:
        who = nc.imu_reg(0x75)
        out['who'] = who[0] if who else None
        rows = []
        for _ in range(n):
            r = nc.imu_reg(0x43, 6)
            if r:
                rows.append([((r[2 * i] << 8) | r[2 * i + 1]) - (65536 if r[2 * i] & 0x80 else 0) for i in range(3)])
            time.sleep_ms(10)
        if len(rows) > 5:
            std = []
            for axis in range(3):
                col = [row[axis] for row in rows]
                m = sum(col) / len(col)
                std.append((sum((v - m) * (v - m) for v in col) / len(col)) ** 0.5)
            out['std'] = std
            out['n'] = len(rows)
    finally:
        nc.imu_hold(False)
    return out
def chassis():
    out = {}
    keep = safe(nc.chassis_sense)
    for pin in __SENSE__:
        nc.chassis_sense(pin)
        time.sleep_ms(1400)
        c = nc.chassis_sense()
        out[str(pin)] = {'raw': c.get('raw'), 'mv': c.get('mv'), 'errors': c.get('errors')}
    if isinstance(keep, dict) and keep.get('pin') is not None:
        nc.chassis_sense(keep['pin'])
    return out
def snapshot(label, with_chassis=True):
    s = {'label': label, 't_ms': tms()}
    s['shield'] = safe(nc.shield_state)
    bats = []
    for _ in range(4):
        bats.append(nc.battery()[0])
        time.sleep_ms(250)
    s['battery_mv_series'] = bats
    s['alive'] = alive_probe()
    s['gyro'] = safe(gyro_noise)
    if with_chassis:
        s['chassis'] = safe(chassis)
    s['peripherals'] = safe(nc.peripherals)
    s['power_level'] = safe(nc.power_level)
    return s
'''

SNAPSHOT_CODE = r'''
emit(snapshot('__LABEL__'))
'''

STEP_CODE = r'''
STEP = '__STEP__'
before = snapshot('before')
emit(before)
action = {'step': STEP, 'ok': None}
t0 = tms()
if STEP.startswith('reset:') and STEP != 'reset:full':
    action['ok'] = safe(nc.hw_step, STEP[6:])
elif STEP == 'reset:full':
    action['ok'] = safe(nc.system_reset, 3)
    emit({'action': action, 'note': 'robot restarts now; take the after snapshot with: snapshot --label after_full'})
elif STEP.startswith('periph:'):
    _, name, mode = STEP.split(':')
    action['ok'] = safe(nc.peripheral, name, mode, 80 if name == 'cpu' and mode == 'on' else 0, name == 'imu' and mode == 'off')
action['ms'] = time.ticks_diff(tms(), t0)
if STEP != 'reset:full':
    time.sleep_ms(1500)
    emit({'action': action})
    emit(snapshot('after'))
'''

FIND_CODE = r'''
import machine
CAND = __GPIO__
AW = __AW__
HOLD = __HOLD__
base = alive_probe()
emit({'baseline': base})
def judge(tag, what):
    a = alive_probe(300)
    drop = (not a['shield_alive']) or (base['modules'] != a['modules']) or (
        base['battery_validity'] == 'fresh' and a['battery_validity'] != 'fresh')
    emit({'toggle': what, 'phase': tag, 'alive': a, 'dropped': drop})
    return drop
for pin in CAND:
    what = 'gpio%d' % pin
    try:
        p = machine.Pin(pin, machine.Pin.OUT)
        p.value(1)
        time.sleep_ms(HOLD)
        judge('high', what)
        p.value(0)
        time.sleep_ms(HOLD)
        judge('low', what)
    except Exception as e:
        emit({'toggle': what, 'error': repr(e)})
    finally:
        try:
            machine.Pin(pin, machine.Pin.IN)
        except Exception:
            pass
    judge('released', what)
for addr, channel in AW:
    what = 'aw%02x_%d' % (addr, channel)
    try:
        nc.aw_probe(1)
        time.sleep_ms(HOLD)
        judge('high', what)
        nc.aw_probe(0)
        time.sleep_ms(HOLD)
        judge('low', what)
    except Exception as e:
        emit({'toggle': what, 'error': repr(e)})
    finally:
        safe(nc.aw_probe, -1)
    judge('released', what)
emit({'done': True})
'''


def _fill(code, **values):
    out = PRELUDE + code
    values.setdefault("SENSE", repr(tuple(SENSE_PINS)))
    for key, value in values.items():
        out = out.replace("__%s__" % key, str(value))
    return out


def build_snapshot_snippet(label="snapshot"):
    return _fill(SNAPSHOT_CODE, LABEL=label)


def valid_step(step):
    """True for reset:<step>, reset:full and periph:<name>:<mode>."""
    parts = step.split(":")
    if parts[0] == "reset" and len(parts) == 2:
        return parts[1] in STEPS or parts[1] == "full"
    if parts[0] == "periph" and len(parts) == 3:
        return parts[1] in PERIPHERALS and parts[2] in PERIPH_MODES
    return False


def build_step_snippet(step):
    if not valid_step(step):
        raise ValueError("unknown step %r" % step)
    return _fill(STEP_CODE, STEP=step)


def build_find_snippet(hold_ms=300, gpios=None, aw=None):
    gpios = gpio_candidates() if gpios is None else list(gpios)
    for pin in gpios:
        if GPIO_REASON.get(pin, "unknown pin") is not None:
            raise ValueError("GPIO%d is not a candidate (%s)" % (pin, GPIO_REASON.get(pin, "unknown pin")))
    aw = list(AW_CANDIDATES) if aw is None else list(aw)
    for item in aw:
        if tuple(item) not in AW_CANDIDATES:
            raise ValueError("AW9523B pin %r is not an unused pin" % (item,))
    return _fill(FIND_CODE, GPIO=repr(gpios), AW=repr(aw), HOLD=int(hold_ms))


# ---------------------------------------------------------------------------------------------
# Host side: parsing, summary, comparison.
# ---------------------------------------------------------------------------------------------
def parse_records(text):
    """Every record the snippet printed ('PHP1 {...}' lines), in order; malformed lines are skipped."""
    out = []
    for line in text.splitlines():
        if not line.startswith(MARK):
            continue
        body = line[len(MARK):]
        try:
            out.append(json.loads(body))
        except ValueError:
            try:
                out.append(ast.literal_eval(body))
            except (ValueError, SyntaxError):
                continue
    return out


def summarise(snap):
    """Flat dict of the comparable fields of one snapshot."""
    out = {}
    shield = snap.get("shield") or {}
    if isinstance(shield, dict) and "state" in shield:
        out["shield.state"] = shield.get("state")
        out["shield.needs_power_cycle"] = shield.get("needs_power_cycle")
    alive = snap.get("alive") or {}
    out["shield.alive"] = alive.get("shield_alive")
    out["modules"] = ",".join(alive.get("modules") or []) if isinstance(alive.get("modules"), list) else alive.get("modules")
    out["sonar"] = alive.get("sonar_validity")
    out["battery.validity"] = alive.get("battery_validity")
    series = [v for v in (snap.get("battery_mv_series") or []) if isinstance(v, (int, float))]
    if series:
        out["battery.mv_mean"] = round(statistics.mean(series), 1)
        out["battery.mv_range"] = max(series) - min(series)
    gyro = snap.get("gyro") or {}
    out["imu.who_am_i"] = gyro.get("who")
    if gyro.get("std"):
        out["gyro.std_counts_max"] = round(max(gyro["std"]), 2)
    for pin, value in sorted((snap.get("chassis") or {}).items()):
        if isinstance(value, dict):
            out["chassis.gpio%s.raw" % pin] = value.get("raw")
    periph = snap.get("peripherals") or {}
    for name in PERIPHERALS:
        entry = periph.get(name)
        if isinstance(entry, dict):
            out["periph.%s" % name] = "%s/%s" % (entry.get("mode"), entry.get("actual"))
    return out


def compare(before, after, battery_drop_mv=60):
    """Changes between two snapshots: (key, before, after) triples plus plain findings."""
    a, b = summarise(before), summarise(after)
    changes = [(key, a.get(key), b.get(key)) for key in sorted(set(a) | set(b)) if a.get(key) != b.get(key)]
    findings = []
    if a.get("shield.alive") and not b.get("shield.alive"):
        findings.append("shield stopped answering")
    if a.get("modules") and a.get("modules") != b.get("modules"):
        findings.append("mBuild modules changed: %s -> %s" % (a.get("modules"), b.get("modules")))
    mv0, mv1 = a.get("battery.mv_mean"), b.get("battery.mv_mean")
    if mv0 is not None and mv1 is not None and mv0 - mv1 >= battery_drop_mv:
        findings.append("battery mV dropped by %.0f" % (mv0 - mv1))
    g0, g1 = a.get("gyro.std_counts_max"), b.get("gyro.std_counts_max")
    if g0 is not None and g1 is not None and g1 > max(3 * g0, g0 + 20):
        findings.append("gyro noise rose from %.1f to %.1f counts" % (g0, g1))
    if a.get("imu.who_am_i") != b.get("imu.who_am_i"):
        findings.append("IMU WHO_AM_I changed: %s -> %s" % (a.get("imu.who_am_i"), b.get("imu.who_am_i")))
    return changes, findings


def power_dropped(records):
    """The toggles after which the shield or the mBuild modules went away: [(what, phase), ...]."""
    return [(r["toggle"], r.get("phase")) for r in records if isinstance(r, dict) and r.get("dropped")]


def format_changes(changes, findings):
    lines = ["%-28s %-26s %s" % ("field", "before", "after")]
    lines += ["%-28s %-26s %s" % (key, old, new) for key, old, new in changes]
    lines += ["finding: " + text for text in findings] or ["no finding: shield and modules unchanged"]
    return "\n".join(lines)


# ---------------------------------------------------------------------------------------------
# Command line.
# ---------------------------------------------------------------------------------------------
def run_snippet(device, code, timeout):
    from robot_repl import run

    return run(device, code, timeout)


def _save(out_dir, name, records):
    path = Path(out_dir)
    path.mkdir(parents=True, exist_ok=True)
    target = path / ("%s.json" % name)
    target.write_text(json.dumps(records, indent=1, sort_keys=True))
    return target


def cmd_snapshot(args):
    out, err = run_snippet(args.device, build_snapshot_snippet(args.label), args.timeout)
    records = parse_records(out)
    if not records:
        sys.stderr.write("no result. stdout:\n%s\nstderr:\n%s\n" % (out, err))
        return 1
    if args.out:
        print("saved %s" % _save(args.out, args.label, records))
    for key, value in sorted(summarise(records[-1]).items()):
        print("%-28s %s" % (key, value))
    return 0


def cmd_step(args):
    if not valid_step(args.step):
        sys.stderr.write("unknown step %r (reset:<%s|full> or periph:<name>:<on|off|auto>)\n"
                         % (args.step, "|".join(STEPS)))
        return 2
    out, err = run_snippet(args.device, build_step_snippet(args.step), args.timeout)
    records = parse_records(out)
    snaps = [r for r in records if isinstance(r, dict) and "label" in r]
    actions = [r["action"] for r in records if isinstance(r, dict) and "action" in r]
    name = args.step.replace(":", "_")
    if args.out:
        print("saved %s" % _save(args.out, name, records))
    print("action: %s" % (actions[-1] if actions else None))
    if len(snaps) >= 2:
        print(format_changes(*compare(snaps[0], snaps[-1])))
    elif args.step == "reset:full":
        print("robot restarting; read the result after it is back:\n"
              "  snapshot --label after_full --out DIR   (shield, modules, IMU, peripherals)")
    else:
        sys.stderr.write("incomplete result. stdout:\n%s\nstderr:\n%s\n" % (out, err))
        return 1
    return 0


def cmd_find(args):
    print(plan_text(args.execute, args.hold_ms))
    if not args.execute:
        print("\ndry run: nothing was driven. Add --execute to toggle the pins above.")
        return 0
    if not args.yes:
        answer = input("\nDrive exactly these pins now? The shield or the mBuild chain may drop out; unplug USB, "
                       "chassis off 10 s, on recovers it. [y/N] ")
        if answer.strip().lower() != "y":
            print("aborted")
            return 1
    out, err = run_snippet(args.device, build_find_snippet(args.hold_ms), args.timeout)
    records = parse_records(out)
    if args.out:
        print("saved %s" % _save(args.out, "find_power_switch", records))
    dropped = power_dropped(records)
    for what, phase in dropped:
        print("POWER DROP after %s (%s)" % (what, phase))
    print("%d toggles checked, %d with a drop" % (sum(1 for r in records if "toggle" in r and "phase" in r), len(dropped)))
    if err:
        sys.stderr.write(err)
    return 0


def cmd_diff(args):
    files = sorted(Path(args.dir).glob("*.json"))
    if not files:
        sys.stderr.write("no records in %s\n" % args.dir)
        return 2
    snaps = []
    for f in files:
        data = json.loads(f.read_text())
        snaps += [r for r in data if isinstance(r, dict) and "label" in r] if isinstance(data, list) else []
    if len(snaps) < 2:
        sys.stderr.write("need at least two snapshots\n")
        return 2
    print(format_changes(*compare(snaps[0], snaps[-1])))
    return 0


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    sub = ap.add_subparsers(dest="cmd", required=True)
    p = sub.add_parser("plan", help="print what find-power-switch toggles; never connects")
    p.add_argument("--hold-ms", type=int, default=300)
    p.set_defaults(fn=lambda a: print(plan_text(False, a.hold_ms)) or 0)
    for name, fn in (("snapshot", cmd_snapshot), ("step", cmd_step), ("find-power-switch", cmd_find)):
        p = sub.add_parser(name)
        p.add_argument("--device", default="/dev/ttyUSB0")
        p.add_argument("--out", help="directory for the JSON record")
        p.add_argument("--timeout", type=float, default=180.0)
        if name == "snapshot":
            p.add_argument("--label", default="snapshot")
        if name == "step":
            p.add_argument("step", help="reset:<step>|reset:full|periph:<name>:<on|off|auto>")
        if name == "find-power-switch":
            p.add_argument("--execute", action="store_true", help="really toggle (default: dry run)")
            p.add_argument("--yes", action="store_true", help="do not ask for confirmation with --execute")
            p.add_argument("--hold-ms", type=int, default=300)
        p.set_defaults(fn=fn)
    p = sub.add_parser("diff", help="compare the first and last snapshot in DIR")
    p.add_argument("dir")
    p.set_defaults(fn=cmd_diff)
    args = ap.parse_args(argv)
    return args.fn(args)


if __name__ == "__main__":
    sys.exit(main())
