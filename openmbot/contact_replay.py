"""Replay qualification of the passive contact detector (firmware/core/contact_logic.c, docs/CONTACT.md).

The real C file runs on the host through tests/contact_host.c (with the real attitude filter for the gravity estimate)
over labelled streams: the synthetic corpus (openmbot.contact_synth) and Gazebo wall/limit traces. The host IMPACT rule
of sensor_events (IMU-only branch: impulses against a running-median residual) is run on the same samples for comparison.
"""
from __future__ import annotations

import ctypes
import json
import pathlib
import shutil
import subprocess
import tempfile
from collections import defaultdict

import numpy as np

from . import sensor_features as F
from .contact_synth import ACCEL_FULL_SCALE, G

ROOT = pathlib.Path(__file__).resolve().parents[1]
CORE = ROOT / "firmware/core"
DIRS = ["NONE", "FRONT", "FRONT_LEFT", "FRONT_RIGHT", "REAR", "REAR_LEFT", "REAR_RIGHT"]
SONAR = ["ABSENT", "STALE", "NEAR", "FAR", "NA"]
MATCH_BEFORE_S, MATCH_AFTER_S = 0.05, 0.60        # an event counts for a truth contact inside [t - 0.05, t + 0.6]


class Event(ctypes.Structure):
    _fields_ = [("onset_us", ctypes.c_int64), ("detect_us", ctypes.c_int64), ("dir", ctypes.c_int), ("sonar", ctypes.c_int)] + [
        (n, ctypes.c_float) for n in ("peak_decel", "jerk", "dv", "speed_mps", "yaw_kick_rps", "confidence", "sonar_m")] + [("flags", ctypes.c_uint32)]


class Stats(ctypes.Structure):
    _fields_ = [("events", ctypes.c_uint32), ("rejected", ctypes.c_uint32 * 4), ("last", Event)]


_LIB = None


def load_lib(build_dir=None):
    """Compile (once) and load the host harness: attitude_logic.c + contact_logic.c + tests/contact_host.c."""
    global _LIB
    if _LIB is not None:
        return _LIB
    cc = shutil.which("cc") or shutil.which("gcc")
    if cc is None:
        raise RuntimeError("no C compiler")
    out = pathlib.Path(build_dir or tempfile.mkdtemp()) / "contact_host.so"
    subprocess.run([cc, "-O2", "-shared", "-fPIC", "-I", str(CORE), str(CORE / "attitude_logic.c"),
                    str(CORE / "contact_logic.c"), str(ROOT / "tests/contact_host.c"), "-o", str(out), "-lm"],
                   check=True, timeout=120)
    lib = ctypes.CDLL(str(out))
    fp = ctypes.POINTER(ctypes.c_float)
    lib.contact_replay.argtypes = [ctypes.c_long, ctypes.POINTER(ctypes.c_double)] + [fp] * 8 + [
        ctypes.POINTER(Event), ctypes.c_int, ctypes.POINTER(Stats), ctypes.c_float]
    lib.contact_bench_ns.argtypes = [ctypes.c_long, ctypes.c_long]
    lib.contact_bench_ns.restype = ctypes.c_double
    assert lib.contact_event_size() == ctypes.sizeof(Event) and lib.contact_stats_size() == ctypes.sizeof(Stats)
    _LIB = lib
    return lib


def _f32(a):
    return np.ascontiguousarray(a, dtype=np.float32)


def run_detector(clip, confirm_s=0.0):
    """Events of the C detector on one stream, as dicts (times in seconds, device clock = clip time)."""
    lib = load_lib()
    n = len(clip.t)
    t = np.ascontiguousarray(clip.t, dtype=np.float64)
    arrays = [_f32(clip.acc.reshape(-1)), _f32(clip.gyro.reshape(-1)), _f32(clip.cmd_v), _f32(clip.cmd_w), _f32(clip.wheel_v),
              _f32(clip.wheel_w), _f32(clip.sonar), _f32(clip.sonar_age)]
    events = (Event * 256)()
    stats = Stats()
    fp = ctypes.POINTER(ctypes.c_float)
    count = lib.contact_replay(n, t.ctypes.data_as(ctypes.POINTER(ctypes.c_double)), *[a.ctypes.data_as(fp) for a in arrays],
                               events, 256, ctypes.byref(stats), confirm_s)
    out = []
    for i in range(count):
        e = events[i]
        out.append({"onset_s": (e.onset_us - 1) * 1e-6, "detect_s": (e.detect_us - 1) * 1e-6, "dir": DIRS[e.dir],
                    "sonar": SONAR[e.sonar], "peak_decel": e.peak_decel, "jerk": e.jerk, "dv": e.dv, "speed": e.speed_mps,
                    "yaw_kick": e.yaw_kick_rps, "confidence": e.confidence, "sonar_m": e.sonar_m, "flags": e.flags})
    return out, list(stats.rejected)


def host_impact(clip, decimate=1):
    """sensor_events IMPACT, IMU-only branch (analyze() -> _impact_events without audio) on the same samples."""
    acc = (clip.acc / G)[::decimate]
    t_us = (clip.t * 1e6)[::decimate]
    spikes = acc - np.stack([F.moving_median(acc[:, i], 7) for i in range(3)], axis=1)
    times, _, _ = F.detect_impulses(t_us, spikes)
    return [float(x) * 1e-6 for x in times]


def match(truth, times, before=MATCH_BEFORE_S, after=MATCH_AFTER_S):
    """First event time per truth contact inside the window and the events matching no truth."""
    used = set()
    hits = []
    for tc in truth:
        cand = [i for i, x in enumerate(times) if tc - before <= x <= tc + after and i not in used]
        if cand:
            used.add(cand[0])
            hits.append((tc, times[cand[0]], cand[0]))
        else:
            hits.append((tc, None, None))
    extra = [x for i, x in enumerate(times) if i not in used]
    return hits, extra


def score_window(name, group, label, t0, t1, truth, events, impact200, impact50, meta=None):
    """Score the events (and the two host IMPACT lists) that fall inside [t0, t1) against the truth contacts of that window."""
    inside = lambda xs, key=None: [x for x in xs if t0 <= (x[key] if key else x) < t1]
    ev = inside(events, "detect_s")
    detect = [e["detect_s"] for e in ev]
    hits, extra = match(truth, detect)
    res = {"clip": name, "group": group, "label": label, "duration_s": float(t1 - t0), "contacts": len(truth),
           "hit": sum(h[1] is not None for h in hits), "extra": len(extra), "meta": meta or {}}
    res["latency_s"] = [round(h[1] - h[0], 4) for h in hits if h[1] is not None]
    hit_events = [ev[h[2]] for h in hits if h[2] is not None]
    res["event"] = hit_events[0] if hit_events else None
    res["extra_events"] = [ev[i] for i in range(len(ev)) if detect[i] in extra]
    for key, times in (("impact200", impact200), ("impact50", impact50)):
        ihits, iextra = match(truth, inside(times))
        res[f"{key}_hit"] = sum(h[1] is not None for h in ihits)
        res[f"{key}_extra"] = len(iextra)
        res[f"{key}_latency_s"] = [round(h[1] - h[0], 4) for h in ihits if h[1] is not None]
    return res


def score_clip(clip, confirm_s=0.0):
    ev = run_detector(clip, confirm_s)[0]
    return score_window(clip.name, clip.group, clip.label, clip.t[0], clip.t[-1] + 1e-9, clip.truth, ev,
                        host_impact(clip, 1), host_impact(clip, 4), clip.meta)


# ----------------------------------------------------------------------------- Gazebo traces

WHEEL_R = 0.0319
TRACK = 0.106
WALL_FRONT_X = 1.50 - 0.1065      # world geometry (sim/gazebo/generate.py, limits.py): front wall face minus the sonar tube front


def _gazebo_full(path):
    """The whole trace as one Clip (the detector and the attitude filter run over it continuously, like on the robot)
    plus the segment table and the truth poses."""
    from .contact_synth import Clip
    rows = [json.loads(l) for l in open(path)]
    seg = [(r["t"], r["value"]) for r in rows if r["kind"] == "segment"]
    if not seg:
        return None
    by = defaultdict(list)
    for r in rows:
        by[r["kind"]].append(r)
    imu = by["imu"]
    t = np.array([r["t"] for r in imu])
    acc = np.clip(np.array([r["value"][0] for r in imu]), -ACCEL_FULL_SCALE, ACCEL_FULL_SCALE)
    gyro = np.array([r["value"][1] for r in imu])

    def held(kind, f):
        times = np.array([r["t"] for r in by[kind]])
        vals = np.array([f(r["value"]) for r in by[kind]], dtype=float)
        idx = np.clip(np.searchsorted(times, t, side="right") - 1, 0, len(times) - 1)
        return vals[idx], t - times[idx]

    if by["motor_left"]:
        tl, _ = held("motor_left", lambda v: v[0])
        tr_, _ = held("motor_right", lambda v: v[0])
        cmd_v, cmd_w = WHEEL_R * (tl + tr_) / 2, WHEEL_R * (tr_ - tl) / TRACK
    else:
        cmd_v, _ = held("command", lambda v: v[0])
        cmd_w, _ = held("command", lambda v: v[1])
    wl, _ = held("wheels", lambda v: v[0][1])
    wr, _ = held("wheels", lambda v: v[1][1])
    sonar, age = held("sonar", lambda v: v)
    truth = np.array([[r["t"]] + r["value"] for r in by["truth"]])
    clip = Clip(pathlib.Path(path).stem, "gazebo", "negative", t, acc, gyro, cmd_v, cmd_w, WHEEL_R * (wl + wr) / 2,
                WHEEL_R * (wr - wl) / TRACK, sonar, age)
    return clip, seg, truth


def gazebo_results(path):
    """Score every limit-trial segment of one Gazebo trace. The wall approach of an uncontrolled run is a contact (truth: the
    front face reaches the wall); it is scored twice, with the raw samples and with the chip's low-pass impulse
    reconstructed (see _reconstruct_wall); every other segment is a negative (the chock is reported, not scored)."""
    full = _gazebo_full(path)
    if full is None:
        return []
    clip, seg, truth = full
    stem = clip.name
    surface = _surface_of(stem)
    ends = [x[0] for x in seg[1:]] + [clip.t[-1]]
    events = run_detector(clip)[0]
    imp200, imp50 = host_impact(clip, 1), host_impact(clip, 4)
    out = []
    wall = None
    for (t0, name), t1 in zip(seg, ends):
        meta = {"file": stem, "surface": surface, "segment": name}
        if name == "wall_approach":
            tsel = truth[(truth[:, 0] >= t0) & (truth[:, 0] < t1)]
            hit = np.flatnonzero(tsel[:, 1] >= WALL_FRONT_X - 0.002)
            if len(hit):
                wall = (t0, t1, float(tsel[hit[0], 0]))
                out.append(score_window(f"{stem}:wall_approach", "gazebo_wall_raw_samples", "contact_raw", t0, t1, [wall[2]],
                                        events, imp200, imp50, meta))
                continue
            group = "gazebo_wall_stopped_by_controller"
        elif name == "left_wheel_chock":
            out.append(score_window(f"{stem}:{name}", "gazebo_chock", "ambiguous", t0, t1, [], events, imp200, imp50, meta))
            continue
        else:
            group = f"gazebo_{name}"
        out.append(score_window(f"{stem}:{name}", group, "negative", t0, t1, [], events, imp200, imp50, meta))
    if wall:
        t0, t1, tc = wall
        rec = _reconstruct_wall(clip, tc, truth)
        ev2 = run_detector(rec)[0]
        out.append(score_window(f"{stem}:wall_approach+lowpass", "gazebo_wall_lowpass", "contact", t0, t1, [tc], ev2,
                                host_impact(rec, 1), host_impact(rec, 4), {"file": stem, "surface": surface,
                                "reconstructed_dv": rec.meta["reconstructed_dv"]}))
    return out


def _surface_of(stem):
    parts = stem.split("-")
    return parts[1] if len(parts) > 1 else "?"


def _reconstruct_wall(clip, tc, truth):
    """Wall contact as the chip would report it: the Gazebo IMU samples the 1 kHz physics instantaneously (no 42 Hz low-pass), so a
    rigid wall stop of a millisecond falls between samples and is mostly missed. Remove the aliased spike samples and add the
    impulse of the truth velocity loss through the chip's 2nd-order 42 Hz low-pass (evaluated on a 1 kHz grid)."""
    from copy import copy

    from scipy.signal import butter, lfilter
    out = copy(clip)
    out.acc = clip.acc.copy()
    tt, tx = truth[:, 0], truth[:, 1]

    def speed(a, b):
        sel = (tt >= a) & (tt <= b)
        return float(np.polyfit(tt[sel], tx[sel], 1)[0]) if sel.sum() >= 3 else 0.0

    dv = speed(tc - 0.12, tc - 0.02) - speed(tc + 0.05, tc + 0.15)
    win = (clip.t >= tc - 0.02) & (clip.t <= tc + 0.12)
    ax = out.acc[:, 0]
    ref = np.median(ax[win]) if win.any() else 0.0
    spikes = win & (np.abs(ax - ref) > 6.0)
    ax[spikes] = ref
    fine_t = np.arange(clip.t[0], clip.t[-1], 0.001)
    imp = np.zeros(len(fine_t))
    imp[int(round((tc - clip.t[0]) / 0.001))] = -dv / 0.001
    b, a = butter(2, 42.0, fs=1000.0)
    ax += np.interp(clip.t, fine_t, lfilter(b, a, imp))
    out.acc[:, 0] = np.clip(ax, -ACCEL_FULL_SCALE, ACCEL_FULL_SCALE)
    out.meta = {"reconstructed_dv": round(dv, 3)}
    return out


# ----------------------------------------------------------------------------- aggregation

def summarize(results):
    """Per group: clips, truth contacts, hits, misses, extras, false positives per minute, latency (ms) for both detectors."""
    groups = defaultdict(list)
    for r in results:
        groups[r["group"]].append(r)
    rows = {}
    for g, rs in sorted(groups.items()):
        minutes = sum(r["duration_s"] for r in rs) / 60.0
        lat = [x for r in rs for x in r["latency_s"]]
        row = {"label": rs[0]["label"], "clips": len(rs), "minutes": round(minutes, 2), "contacts": sum(r["contacts"] for r in rs),
               "hit": sum(r["hit"] for r in rs), "miss": sum(r["contacts"] - r["hit"] for r in rs),
               "extra": sum(r["extra"] for r in rs)}
        row["fp_per_min"] = round(row["extra"] / minutes, 2) if rs[0]["label"] != "ambiguous" else None
        if lat:
            row["latency_ms"] = {"min": round(min(lat) * 1e3), "median": round(float(np.median(lat)) * 1e3),
                                 "max": round(max(lat) * 1e3)}
        for key in ("impact200", "impact50"):
            h = sum(r[f"{key}_hit"] for r in rs)
            ex = sum(r[f"{key}_extra"] for r in rs)
            ilat = [x for r in rs for x in r[f"{key}_latency_s"]]
            row[key] = {"hit": h, "miss": row["contacts"] - h, "extra": ex, "fp_per_min": round(ex / minutes, 2)}
            if ilat:
                row[key]["latency_ms_median"] = round(float(np.median(ilat)) * 1e3)
        rows[g] = row
    return rows


def sonar_breakdown(results):
    """Contact clips by speed and sonar state: hits and misses of the detector and of the host IMPACT rule."""
    out = defaultdict(lambda: {"clips": 0, "hit": 0, "impact200_hit": 0, "impact50_hit": 0, "latency_ms": []})
    for r in results:
        if r["label"] != "contact" or "speed" not in r.get("meta", {}):
            continue
        m = r["meta"]
        key = f"{m['sonar']}/{m['speed']:.1f}"
        o = out[key]
        o["clips"] += 1
        o["hit"] += r["hit"]
        o["impact200_hit"] += r["impact200_hit"]
        o["impact50_hit"] += r["impact50_hit"]
        o["latency_ms"] += [x * 1e3 for x in r["latency_s"]]
        if r["event"]:
            o.setdefault("sonar_reported", defaultdict(int))[r["event"]["sonar"]] += 1
    return {k: {**{a: b for a, b in v.items() if a not in ("latency_ms", "sonar_reported")},
                "median_latency_ms": round(float(np.median(v["latency_ms"]))) if v["latency_ms"] else None,
                "sonar_reported": dict(v.get("sonar_reported", {}))} for k, v in sorted(out.items())}


def confusion(results):
    """Clip level: contact clips (detected / missed) and negative clips (with / without an event), for both detectors."""
    def tab(prefix):
        k = (lambda r, n: r[f"{prefix}_{n}"]) if prefix else (lambda r, n: r[n])
        contact = [r for r in results if r["label"] == "contact"]
        neg = [r for r in results if r["label"] == "negative"]
        return {"contact_detected": sum(k(r, "hit") > 0 for r in contact), "contact_missed": sum(k(r, "hit") == 0 for r in contact),
                "negative_with_event": sum(k(r, "extra") > 0 for r in neg), "negative_quiet": sum(k(r, "extra") == 0 for r in neg),
                "events_on_negatives": sum(k(r, "extra") for r in neg), "negative_minutes": round(sum(r["duration_s"] for r in neg) / 60, 2),
                "extra_events_on_contact_clips": sum(k(r, "extra") for r in contact)}
    return {"contact_logic": tab(""), "host_impact_200hz": tab("impact200"), "host_impact_50hz": tab("impact50")}


def peak_sweep(results, levels=(0.0, 3.0, 4.0, 6.0, 10.0)):
    """What a minimum peak deceleration would do: contacts kept and false events kept (events carry their peak)."""
    out = []
    contacts = [r for r in results if r["label"] == "contact"]
    minutes = sum(r["duration_s"] for r in results if r["label"] == "negative") / 60
    for lvl in levels:
        kept = sum(1 for r in contacts if r["event"] and r["event"]["peak_decel"] >= lvl)
        fps = sum(1 for r in results if r["label"] == "negative" for e in r["extra_events"] if e["peak_decel"] >= lvl)
        out.append({"min_peak_m_s2": lvl, "contacts_detected": kept, "contacts": len(contacts), "false_events": fps,
                    "fp_per_min": round(fps / minutes, 2)})
    return out


def qualify(gazebo_dir=None, confirm_s=0.0, seeds=4):
    """Run the whole replay qualification and return a JSON-serialisable summary."""
    from .contact_synth import build_corpus
    synthetic = [score_clip(c, confirm_s) for c in build_corpus(seeds)]
    out = {"config": {"confirm_s": confirm_s, "seeds": seeds},
           "synthetic": {"groups": summarize(synthetic), "by_sonar_and_speed": sonar_breakdown(synthetic),
                         "confusion": confusion(synthetic), "peak_sweep": peak_sweep(synthetic)}}
    if gazebo_dir and pathlib.Path(gazebo_dir).is_dir():
        gz = []
        files = sorted(pathlib.Path(gazebo_dir).glob("*.jsonl"))
        for f in files:
            gz += gazebo_results(f)
        out["gazebo"] = {"files": len({r["meta"]["file"] for r in gz}), "segments": len(gz), "groups": summarize(gz),
                         "confusion": confusion(gz), "peak_sweep": peak_sweep(gz)}
    return out
