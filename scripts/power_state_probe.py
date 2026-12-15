#!/usr/bin/env python3
"""Read-only probe for the robot's power / operating state signals (chassis switch, USB-only, charger).

    python3 scripts/power_state_probe.py --label switch_off_usb --out DIR [--device /dev/ttyUSB0]
    python3 scripts/power_state_probe.py --diff DIR

The first form runs one read-only MicroPython snippet over USB (scripts/robot_repl.py: Link
MAINTENANCE, raw REPL, reset afterwards, so do not use it while someone is driving) and saves
DIR/<label>.json (raw samples plus a derived summary). Repeat it for every physical state (switch
off / on, USB only, charger plugged / unplugged, charge complete), then `--diff DIR` prints a compact
table of every derived field that differs between the labels. That table is the result.

What the snippet touches (all read-only, nothing is written to any peripheral or register):
  * native_core getters: battery, encoders, sonar, color_sensor, drivers, health, status, odometry.
  * native_core.expander_inputs(): AW9523B input ports 0x00/0x01 of 0x58 and 0x5B (existing task).
  * GPIO levels through machine.mem32 reads of the ESP32 GPIO_IN/OUT/ENABLE registers: no pin is
    reconfigured, so it is safe for pins in use. (Fallback without mem32: machine.Pin(n, IN) on the
    input-only pins 34, 36-39 that no firmware code uses.)
  * ADC1 on GPIO32/33/34/36/37/38/39 (GPIO35 is the microphone and is skipped; output-enabled pins
    are skipped). machine.ADC only switches the pad to analog input.
  * native_core.mbuild_probe(): query_version frames (F0 blk 12 cs F7) to blocks 0..8 and a listen
    window to catch pushed frames. Opt-in --scan-shield also sends no-argument getter frames for
    shield commands 0x72..0x7E; unknown commands on a shield are not guaranteed harmless, so it is off
    by default.
It never drives motors, never calls mbuild_enumerate (assign_id), the light, report-mode or IMU
register writers, and never opens I2C.
"""
import argparse
import ast
import json
import struct
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))

MARK = "PSP1 "
SCAN_COMMANDS = tuple(range(0x72, 0x7F))  # 114..126; 0x71 (113) is the known battery getter, 127 a setter elsewhere

# ---------------------------------------------------------------------------------------------
# Device side: MicroPython snippet (also runs under CPython with stub modules in the tests).
# ---------------------------------------------------------------------------------------------
SNIPPET = r'''
import time
import native_core as nc
try:
    import json
except ImportError:
    json = None
D = __D__
SCAN = __SCAN__
tms = time.ticks_ms
R = {'schema': 1}
def sec(name, fn):
    try:
        R[name] = fn()
    except Exception as e:
        R[name] = {'error': repr(e)}
def hx(b):
    return ''.join(['%02x' % x for x in b])
def parse(b):
    out = []
    cur = None
    for x in b:
        if x == 0xF0:
            cur = []
        elif x == 0xF7:
            if cur:
                out.append(hx(cur))
            cur = None
        elif cur is not None:
            if x < 0x80:
                cur.append(x)
            else:
                cur = None
    return out
def ask(frame, w):
    t = tms()
    try:
        r = nc.mbuild_probe(bytes(frame), w)
    except Exception as e:
        return [t, w, None, [repr(e)]]
    if not r:
        return [t, w, 0, []]
    return [t, w, len(r), parse(r)]
def ver(b):
    return [0xF0, b, 0x12, (b + 0x12) & 0x7F, 0xF7]
def getter(c):
    return [0xF0, 1, 0x67, 0x07, c, (1 + 0x67 + 7 + c) & 0x7F, 0xF7]
t_start = tms()
up0 = nc.health()['uptime_us']
R['power_level'] = nc.power_level()
sec('status', nc.status)
sec('modules', nc.modules)
d0 = nc.drivers()
R['drivers0'] = d0
sec('odometry0', nc.odometry)
HKEYS = ('startup_error', 'debug_mode', 'debug_gates_open', 'uptime_us', 'imu_ok', 'imu_who_am_i',
         'imu_rate_hz', 'imu_i2c_errors', 'imu_mode', 'board_io_i2c_errors', 'board_io_frame_hz',
         'misses', 'attempts')
def health_subset():
    h = nc.health()
    return {k: h[k] for k in HKEYS if k in h}
sec('health0', health_subset)

# GPIO levels and direction: register reads only (ESP32 GPIO_*_REG), nothing is reconfigured.
GPIO_NOTES = {0: 'strap/boot', 1: 'UART0 tx', 3: 'UART0 rx', 2: 'LCD mosi', 4: 'LCD sck', 12: 'LCD cs',
              26: 'LCD miso park', 13: 'I2S bck', 14: 'I2S ws', 35: 'mic data', 15: 'mBuild rx',
              21: 'mBuild tx', 18: 'I2C scl', 19: 'I2C sda', 5: 'speaker?', 25: 'speaker?', 27: 'speaker?'}
R['gpio'] = {'notes': {str(k): v for k, v in GPIO_NOTES.items()}}
mem = None
try:
    import machine
    mem = machine.mem32
    mem[0x3FF4403C]
except Exception as e:
    mem = None
    R['gpio']['error'] = repr(e)
and0 = and1 = 0xFFFFFFFF
or0 = or1 = 0
if mem is not None:
    R['gpio']['enable'] = ['%08x' % mem[0x3FF44020], '%08x' % mem[0x3FF4402C]]
    R['gpio']['out'] = ['%08x' % mem[0x3FF44004], '%08x' % mem[0x3FF44010]]
    en0 = mem[0x3FF44020]
    en1 = mem[0x3FF4402C]
else:
    en0 = en1 = 0
fallback_pins = {}
if mem is None:
    try:
        for n in (34, 36, 37, 38, 39):
            fallback_pins[n] = machine.Pin(n, machine.Pin.IN)
    except Exception as e:
        R['gpio']['fallback_error'] = repr(e)

# ADC1 on pins nothing in the firmware uses (35 = microphone, skipped; output-enabled pins skipped).
adcs = {}
adc_skip = []
adc_stat = {}
for n in (32, 33, 34, 36, 37, 38, 39):
    try:
        if ((en0 >> n) & 1) if n < 32 else ((en1 >> (n - 32)) & 1):
            adc_skip.append(n)
            continue
        a = machine.ADC(machine.Pin(n))
        a.atten(machine.ADC.ATTN_11DB)
        adcs[n] = a
        adc_stat[str(n)] = {'n': 0, 'min': None, 'max': None, 'sum': 0, 'uv_last': None}
    except Exception as e:
        adc_stat[str(n)] = {'error': repr(e)}
R['adc'] = adc_stat
R['adc_skipped_output_enabled'] = adc_skip

enc = []
bat = []
son = []
col = []
exp = {}
exp_err = 0
i = 0
t0 = tms()
while True:
    el = time.ticks_diff(tms(), t0)
    if el >= D:
        break
    up = up0 + el * 1000
    e = nc.encoders()
    enc.append([el, up] + list(e[0]) + list(e[1]))
    if i % 5 == 0:
        bat.append([el, up] + list(nc.battery()))
        son.append([el, up] + list(nc.sonar()))
        try:
            c = nc.color_sensor()
            col.append([el, up, list(c[0]) if c[0] else None, c[1], c[2], c[3]])
        except Exception as ex:
            col.append([el, up, repr(ex)])
        try:
            x = nc.expander_inputs()
            if x is None:
                exp_err += 1
            else:
                k = hx(x)
                exp[k] = exp.get(k, 0) + 1
        except Exception as ex:
            exp['error'] = repr(ex)
    if i % 2 == 0:
        if mem is not None:
            w0 = mem[0x3FF4403C]
            w1 = mem[0x3FF44040]
            and0 &= w0
            or0 |= w0
            and1 &= w1
            or1 |= w1
        else:
            for n, p in fallback_pins.items():
                if n < 32:
                    v = p.value()
                    and0 &= ~((1 - v) << n)
                    or0 |= v << n
                else:
                    v = p.value()
                    and1 &= ~((1 - v) << (n - 32))
                    or1 |= v << (n - 32)
        for n, a in adcs.items():
            s = adc_stat[str(n)]
            v = a.read_u16()
            s['n'] += 1
            s['sum'] += v
            s['min'] = v if s['min'] is None or v < s['min'] else s['min']
            s['max'] = v if s['max'] is None or v > s['max'] else s['max']
            try:
                s['uv_last'] = a.read_uv()
            except Exception:
                pass
    i += 1
    time.sleep_ms(40)
R['duration_ms'] = time.ticks_diff(tms(), t0)
R['samples'] = i
R['gpio']['in_and'] = ['%08x' % (and0 & 0xFFFFFFFF), '%08x' % (and1 & 0xFFFFFFFF)]
R['gpio']['in_or'] = ['%08x' % or0, '%08x' % or1]
R['enc'] = enc
R['battery'] = bat
R['sonar'] = son
R['color'] = col
R['expander'] = {'counts': exp, 'errors': exp_err,
                 'config_regs_0x04_0x05': 'not readable from MicroPython without touching the owned bus'}
d1 = nc.drivers()
R['drivers1'] = d1
sec('odometry1', nc.odometry)
sec('health1', health_subset)
R['imu'] = {'row0': d0.get('imu'), 'row1': d1.get('imu')}

# Shield liveness over the mBuild bus (query_version only; opt-in getter scan).
def shield():
    out = {'latency': {}, 'probes': [], 'scan': {}}
    for blk in (1, 0):
        out['latency'][str(blk)] = None
        for w in (5, 10, 20, 40, 80, 160):
            r = ask(ver(blk), w)
            out['probes'].append([blk] + r)
            if out['latency'][str(blk)] is None and r[3] and any(f.startswith('%02x12' % blk) for f in r[3]):
                out['latency'][str(blk)] = w
                break
    for rep in range(2):
        for blk in (1, 0, 2, 3, 4, 5, 6, 7, 8):
            out['probes'].append([blk] + ask(ver(blk), 40))
    for rep in range(2):
        out['probes'].append([1] + ask(ver(1), 400))
    if SCAN:
        for c in (0x71,) + tuple(range(0x72, 0x7F)):
            out['scan'][str(c)] = ask(getter(c), 40)
    return out
sec('shield', shield)
R['elapsed_ms'] = time.ticks_diff(tms(), t_start)
if json is not None:
    print('PSP1 ' + json.dumps(R))
else:
    print('PSP1 ' + repr(R))
'''


def build_snippet(duration_ms=3000, scan=False):
    return SNIPPET.replace("__D__", str(int(duration_ms))).replace("__SCAN__", "True" if scan else "False")


# ---------------------------------------------------------------------------------------------
# Host side: parsing, decoding, summary, diff.
# ---------------------------------------------------------------------------------------------
def parse_output(text):
    """Return the probe record dict from the snippet's stdout, or None when absent."""
    for line in reversed(text.splitlines()):
        if line.startswith(MARK):
            body = line[len(MARK):]
            try:
                return json.loads(body)
            except ValueError:
                try:
                    return ast.literal_eval(body)
                except (ValueError, SyntaxError):
                    return None
    return None


def float7(groups):
    """Five 7-bit groups (little end first) of an IEEE binary32, as the shield/sonar replies pack it."""
    if len(groups) != 5 or groups[4] > 0x0F:
        return None
    bits = sum(g << (7 * i) for i, g in enumerate(groups))
    return struct.unpack("<f", struct.pack("<I", bits))[0]


def decode_frame(frame_hex):
    """Classify one frame body (hex, between F0 and F7): dict kind, key, optional values."""
    try:
        body = bytes.fromhex(frame_hex)
    except ValueError:
        return {"kind": "bad", "key": "bad", "hex": frame_hex}
    out = {"hex": frame_hex, "kind": "unknown", "key": "unknown"}
    if len(body) < 3:
        out.update(kind="short", key="short")
        return out
    out["checksum_ok"] = (sum(body[:-1]) & 0x7F) == body[-1]
    block = body[0]
    out["block"] = block
    if body[1] == 0x12:
        kind = "version_request" if len(body) == 3 else "version_reply"
        out.update(kind=kind, key="b%d/%s" % (block, kind), data=body[2:-1].hex())
        return out
    if body[1] == 0x10 and len(body) == 5:
        out.update(kind="assign_reply", key="b%d/assign_reply" % block, type="0x%02x%02x" % (body[2], body[3]))
        return out
    if len(body) >= 5:
        mtype = (body[1] << 8) | body[2]
        cmd = body[3]
        payload = body[4:-1]
        out.update(type="0x%04x" % mtype, cmd=cmd, payload=payload.hex(), kind="cmd",
                   key="b%d/%04x/c%d" % (block, mtype, cmd))
        if mtype == 0x6707:
            if cmd == 0x71:
                volts = float7(payload)
                out.update(kind="shield_battery", volts=None if volts is None else round(volts, 4))
            elif cmd == 0x1A and len(payload) == 6:
                out.update(kind="shield_encoder", port=payload[0], degrees=float7(payload[1:]))
            elif 113 <= cmd <= 127:
                out.update(kind="shield_power_cmd", value=float7(payload))
            else:
                out.update(kind="shield_cmd")
        elif mtype == 0x630F:
            out.update(kind="sonar")
        elif mtype == 0x6320:
            out.update(kind="quad_color")
    return out


def _series(rows, start, n_fields):
    return [r[start:start + n_fields] for r in rows if isinstance(r, list) and len(r) >= start + n_fields]


def _sensor_stats(rows, offset):
    """rows: [t, uptime_us, value, receipt_us, seq, validity(, wire)...]; offset = index of value."""
    if not rows:
        return {"samples": 0}
    values = [r[offset] for r in rows]
    receipts = [r[offset + 1] for r in rows if r[offset + 1] is not None]
    seqs = [r[offset + 2] for r in rows]
    validity = sorted({str(r[offset + 3]) for r in rows})
    ages = [(r[1] - r[offset + 1]) / 1000.0 for r in rows if r[offset + 1] is not None]
    distinct = []
    for v in values:
        if v is not None and v not in distinct:
            distinct.append(v)
    return {
        "samples": len(rows),
        "validity": ",".join(validity),
        "value_first": values[0], "value_last": values[-1],
        "distinct_values": len(distinct),
        "seq_delta": seqs[-1] - seqs[0],
        "receipt_advance_ms": round((receipts[-1] - receipts[0]) / 1000.0, 1) if receipts else None,
        "age_ms_max": round(max(ages), 1) if ages else None,
        "age_ms_last": round(ages[-1], 1) if ages else None,
        "fresh_but_constant": bool("fresh" in validity and len(distinct) <= 1 and seqs[-1] - seqs[0] > 0),
    }


def _bus_delta(raw):
    d0 = (raw.get("drivers0") or {}).get("bus") or {}
    d1 = (raw.get("drivers1") or {}).get("bus") or {}
    out = {}
    for key in ("rx_bytes", "tx_bytes", "misses", "late", "malformed"):
        if key in d0 and key in d1:
            out[key + "_delta"] = d1[key] - d0[key]
    if "rx_bps" in d1:
        out["rx_bps_end"] = d1["rx_bps"]
    return out


def summarise(raw):
    """Stable, diff-friendly scalars derived from a raw probe record."""
    s = {"power_level": raw.get("power_level"), "duration_ms": raw.get("duration_ms")}
    for key, value in (raw.get("status") or {}).items():
        if key not in ("usb_frame_age_ms", "maintenance_idle_s"):
            s["status." + key] = value
    for key, value in (raw.get("modules") or {}).items():
        s["modules." + key] = value

    # Shield liveness and frames.
    shield = raw.get("shield") or {}
    frames, examples, power_counts, power_payload = {}, {}, {}, {}
    version_replies = {}
    battery_volts = []
    probes = list(shield.get("probes") or [])
    for cmd, probe in sorted((shield.get("scan") or {}).items(), key=lambda kv: int(kv[0])):
        probes.append([1] + list(probe))
    scan_replies = {}
    for probe in probes:
        blk, frame_list = probe[0], (probe[4] if len(probe) > 4 else [])
        for f in frame_list or []:
            d = decode_frame(f)
            frames[d["key"]] = frames.get(d["key"], 0) + 1
            examples.setdefault(d["key"], f)
            if d["kind"] == "version_reply":
                version_replies[d["block"]] = version_replies.get(d["block"], 0) + 1
            if d["kind"] == "shield_battery" and d.get("volts") is not None:
                battery_volts.append(d["volts"])
            if d.get("type") == "0x6707" and 113 <= d.get("cmd", 0) <= 127:
                power_counts[d["cmd"]] = power_counts.get(d["cmd"], 0) + 1
                power_payload.setdefault(d["cmd"], d["payload"])
    for cmd, probe in (shield.get("scan") or {}).items():
        replies = [f for f in (probe[3] if len(probe) > 3 else []) if decode_frame(f).get("cmd") == int(cmd)
                   and decode_frame(f).get("type") == "0x6707"]
        scan_replies[int(cmd)] = replies[0] if replies else None
    s["shield.latency_le_ms.b1"] = (shield.get("latency") or {}).get("1")
    s["shield.latency_le_ms.b0"] = (shield.get("latency") or {}).get("0")
    for blk in range(0, 9):
        s["shield.version_replies.b%d" % blk] = version_replies.get(blk, 0)
    for key in sorted(frames):
        s["shield.frames.%s" % key] = frames[key]
        s["shield.frame_example.%s" % key] = examples[key]
    for cmd in sorted(power_counts):
        s["shield.power_cmd.%d.count" % cmd] = power_counts[cmd]
        s["shield.power_cmd.%d.payload" % cmd] = power_payload[cmd]
    for cmd in sorted(scan_replies):
        s["shield.scan.%d" % cmd] = scan_replies[cmd]
    if battery_volts:
        s["shield.probe_battery_volts"] = battery_volts[-1]

    # Bus counters over the sampling window.
    for key, value in _bus_delta(raw).items():
        s["bus." + key] = value

    # Drivers: age of the last good event per driver (shield liveness) and error counts.
    for name, row in sorted((raw.get("drivers1") or {}).items()):
        if name == "bus" or not isinstance(row, dict):
            continue
        for key in ("ok", "errors", "last_ms", "rate_hz"):
            if key in row:
                s["drivers.%s.%s" % (name, key)] = row[key]
        if name == "battery":
            s["drivers.battery.errors_delta"] = row.get("errors", 0) - ((raw.get("drivers0") or {}).get(name) or {}).get("errors", 0)

    # Sensors.
    for key, value in _sensor_stats(raw.get("battery") or [], 2).items():
        s["battery." + key] = value
    enc = raw.get("enc") or []
    for name, offset in (("left", 2), ("right", 7)):
        for key, value in _sensor_stats(enc, offset).items():
            s["encoder.%s.%s" % (name, key)] = value
    for key, value in _sensor_stats(raw.get("sonar") or [], 2).items():
        s["sonar." + key] = value
    colors = [r for r in (raw.get("color") or []) if len(r) >= 6]
    if colors:
        s["color.validity"] = ",".join(sorted({str(r[5]) for r in colors}))
        s["color.value_last"] = colors[-1][2]
        s["color.seq_delta"] = colors[-1][4] - colors[0][4]

    # Expanders.
    expander = raw.get("expander") or {}
    counts = expander.get("counts") or {}
    ports = ("0x58.p0", "0x58.p1", "0x5b.p0", "0x5b.p1")
    for idx, port in enumerate(ports):
        seen = sorted({k[2 * idx:2 * idx + 2] for k in counts if len(k) == 8})
        s["expander.%s" % port] = ",".join(seen) if seen else None
    s["expander.errors"] = expander.get("errors")

    # GPIO: H/L per pin, T when it toggled during the window, O when the pad is an output.
    gpio = raw.get("gpio") or {}
    if "in_and" in gpio:
        and_w = [int(x, 16) for x in gpio["in_and"]]
        or_w = [int(x, 16) for x in gpio["in_or"]]
        en_w = [int(x, 16) for x in gpio.get("enable", ["0", "0"])]
        for pin in range(40):
            word, bit = pin // 32, pin % 32
            if not (or_w[word] >> bit) & 1 and not (and_w[word] >> bit) & 1:
                level = "L"
            elif (and_w[word] >> bit) & 1:
                level = "H"
            else:
                level = "T"
            if (en_w[word] >> bit) & 1:
                level += "(out)"
            s["gpio.%02d" % pin] = level
    # ADC.
    for pin, stat in sorted((raw.get("adc") or {}).items(), key=lambda kv: int(kv[0])):
        if isinstance(stat, dict) and stat.get("n"):
            s["adc.%s.mean_u16" % pin] = round(stat["sum"] / stat["n"])
            s["adc.%s.range_u16" % pin] = stat["max"] - stat["min"]
            if stat.get("uv_last") is not None:
                s["adc.%s.mv" % pin] = round(stat["uv_last"] / 1000.0)
    # IMU.
    imu = raw.get("imu") or {}
    row1 = imu.get("row1") or {}
    for key in ("ok", "errors", "last_ms", "rate_hz"):
        if key in row1:
            s["imu.%s" % key] = row1[key]
    health = raw.get("health1") or {}
    for key in ("imu_ok", "imu_who_am_i", "imu_rate_hz", "startup_error"):
        if key in health:
            s["health.%s" % key] = health[key]
    return s


def save_record(out_dir, label, raw, scan):
    out_dir = Path(out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    record = {"label": label, "time": time.strftime("%Y-%m-%dT%H:%M:%S%z"), "scan_shield": scan,
              "summary": summarise(raw), "raw": raw}
    path = out_dir / ("%s.json" % label)
    path.write_text(json.dumps(record, indent=1, sort_keys=True))
    return path


def load_records(directory):
    records = []
    for path in sorted(Path(directory).glob("*.json")):
        try:
            record = json.loads(path.read_text())
        except ValueError:
            continue
        if isinstance(record, dict) and "summary" in record:
            records.append(record)
    records.sort(key=lambda r: r.get("time", ""))
    return records


def _is_noise(values):
    nums = [v for v in values if isinstance(v, (int, float)) and not isinstance(v, bool)]
    if len(nums) != len(values):
        return False
    lo, hi = min(nums), max(nums)
    return hi - lo <= max(2.0, 0.02 * max(abs(lo), abs(hi)))


def diff_summaries(records):
    """Rows (field, [value per record]) for fields that differ; split into signal and noise."""
    fields = sorted({k for r in records for k in r["summary"]})
    signal, noise = [], []
    for field in fields:
        values = [r["summary"].get(field) for r in records]
        if all(v == values[0] for v in values):
            continue
        (noise if _is_noise(values) else signal).append((field, values))
    return signal, noise


def _cell(value, width):
    text = "-" if value is None else str(value)
    return text if len(text) <= width else text[:width - 1] + "~"


def format_diff(records, width=26):
    labels = [r["label"] for r in records]
    signal, noise = diff_summaries(records)
    name_w = max([len("field")] + [len(f) for f, _ in signal + noise]) if signal or noise else 5
    lines = []

    def table(title, rows):
        lines.append("== %s (%d) ==" % (title, len(rows)))
        if not rows:
            lines.append("  (none)")
            return
        lines.append("  ".join(["%-*s" % (name_w, "field")] + ["%-*s" % (width, _cell(l, width)) for l in labels]))
        for field, values in rows:
            lines.append("  ".join(["%-*s" % (name_w, field)] + ["%-*s" % (width, _cell(v, width)) for v in values]))

    lines.append("labels: " + ", ".join(labels))
    table("fields that differ", signal)
    table("numeric fields that differ only by noise (<=2 or 2%)", noise)
    return "\n".join(lines)


def run_probe(device, duration_s, scan, timeout):
    from robot_repl import run

    out, err = run(device, build_snippet(int(duration_s * 1000), scan), timeout)
    return out, err


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--label", help="name of this physical state, e.g. switch_off_usb")
    ap.add_argument("--out", help="directory for DIR/<label>.json")
    ap.add_argument("--diff", metavar="DIR", help="print the table of fields that differ between the saved labels")
    ap.add_argument("--device", default="/dev/ttyUSB0")
    ap.add_argument("--duration", type=float, default=3.0, help="sampling window in seconds")
    ap.add_argument("--scan-shield", action="store_true",
                    help="also send no-argument getter frames for shield commands 0x72..0x7E (not guaranteed harmless)")
    ap.add_argument("--timeout", type=float, default=60.0)
    args = ap.parse_args(argv)
    if args.diff:
        records = load_records(args.diff)
        if len(records) < 2:
            print("need at least two saved labels in %s (found %d)" % (args.diff, len(records)), file=sys.stderr)
            return 2
        print(format_diff(records))
        return 0
    if not args.label or not args.out:
        ap.error("give --label and --out (or --diff DIR)")
    out, err = run_probe(args.device, args.duration, args.scan_shield, args.timeout)
    raw = parse_output(out)
    if raw is None:
        sys.stderr.write("no probe result. stdout:\n%s\nstderr:\n%s\n" % (out, err))
        return 1
    path = save_record(args.out, args.label, raw, args.scan_shield)
    if err:
        sys.stderr.write(err)
    print("saved %s (%d summary fields)" % (path, len(summarise(raw))))
    return 0


if __name__ == "__main__":
    sys.exit(main())
