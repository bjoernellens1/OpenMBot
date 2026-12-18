"""Offline labelling and scoring of raw IMU captures (docs/CONTACT.md "Capture", scripts/contact_label.py).

A capture (.npz from scripts/contact_capture_read.py) becomes a `contact_synth.Clip` (acceleration in m/s^2 including gravity, gyro, command,
wheel and sonar streams on the device clock), so the same C detector, the host IMPACT rule and the scoring of `contact_replay` run on it.
Labels are rows of a CSV: `kind` (contact or negative), `group` (contact, seam, cable, hard_stop, reversal, turn, pickup, ...), `t0`, `t1`
(seconds on the capture clock, the window the row scores) and, for a contact, `truth` (the onset, seconds).
"""

import csv
import json
import math
from pathlib import Path

import numpy as np

from . import contact_capture as cc
from . import contact_replay as R
from .contact_synth import Clip

G = 9.80665
GYRO_LSB_PER_DPS = 65.5          # +/-500 dps, imu.c
NEGATIVE_CLASSES = ("seam", "cable", "hard_stop", "reversal", "turn", "pickup", "other")
KEYS = {"c": "contact", "s": "seam", "b": "cable", "h": "hard_stop", "r": "reversal", "t": "turn", "p": "pickup", "o": "other"}
FIELDS = ("buffer", "kind", "group", "t0", "t1", "truth", "note")


def infer_accel_lsb(acc_counts):
    """LSB per g from the rest norm of the capture: the nearest of the chip's four ranges to the median |a| (about 1 g)."""
    norm = float(np.median(np.linalg.norm(acc_counts.astype(np.float64), axis=1)))
    return min((16384.0, 8192.0, 4096.0, 2048.0), key=lambda v: abs(math.log(v / max(norm, 1.0))))


def clip_from_records(recs, name="capture", accel_lsb=None, source="all"):
    """Structured records (contact_capture.RECORD) -> Clip. Time starts at 0 at the first record.

    The samples keep their own device times (a direct-mode capture is irregular at about 100 Hz, a FIFO capture sits on a 200 Hz grid); nothing is
    resampled. `source` keeps only the FIFO or only the direct records of a mixed capture. clip.meta["acquisition"] says what resolution that is."""
    if source in ("fifo", "direct"):
        recs = recs[((recs["flags"] & cc.F_DIRECT) != 0) == (source == "direct")]
    split = {name: cc.source_split(recs)}
    recs = recs[np.argsort(recs["t_us"], kind="stable")]
    t = (recs["t_us"] - recs["t_us"][0]).astype(np.float64) * 1e-6
    lsb = accel_lsb or infer_accel_lsb(recs["a"])
    acc = recs["a"].astype(np.float64) * (G / lsb)
    gyro = recs["g"].astype(np.float64) * (math.pi / 180.0 / GYRO_LSB_PER_DPS)
    f = lambda col, k: recs[col].astype(np.float64) * k
    fresh = (recs["flags"] & cc.F_WHEEL_FRESH) != 0
    clip = Clip(name, "capture", "negative", t, acc, gyro, f("cmd_v", 1e-3), f("cmd_w", 1e-3), f("wheel_v", 1e-3) * fresh,
                f("wheel_w", 1e-3) * fresh, f("sonar_mm", 1e-3), f("sonar_age_ms", 1e-3))
    clip.meta = {"accel_lsb_per_g": lsb, "t0_device_us": int(recs["t_us"][0]), "source_filter": source,
                 "acquisition": {"per_buffer": split, **cc.resolution(split)}}
    return clip


def load_capture(path, buffer="ring", accel_lsb=None, source="all"):
    data = np.load(path)
    clip = clip_from_records(data[buffer], f"{buffer}", accel_lsb, source)
    manifest = Path(str(path)[:-4] if str(path).endswith(".npz") else str(path)).with_suffix(".manifest.json")
    if manifest.exists():                      # the robot's own account of the mode, rates and gaps (scripts/contact_capture_read.py)
        m = json.loads(manifest.read_text())
        clip.meta["manifest"] = {"path": str(manifest), "acquisition": m.get("acquisition"), "imu": m.get("imu"), "source": m.get("source")}
    return clip


def resolution_report(clip):
    """Lines the scorer prints first: the capture's real mode/rate/source and what that means for the onset resolution. Never claims 200 Hz
    unless the records are FIFO at about that rate."""
    acq = clip.meta["acquisition"]
    lines = [f"capture resolution: {acq['resolution_text']}"]
    if clip.meta.get("source_filter", "all") != "all":
        lines.append(f"scored source: {clip.meta['source_filter']} records only")
    m = (clip.meta.get("manifest") or {}).get("acquisition")
    if m:
        lines.append(f"manifest: device mode {m.get('device_mode')} ({m.get('device_read_mode')}), configured {m.get('configured_rate_hz')} Hz, measured "
                     f"fifo {m.get('measured_rate_hz', {}).get('fifo')} / direct {m.get('measured_rate_hz', {}).get('direct')} Hz, "
                     f"mode switches {m.get('feed', {}).get('mode_switches')}, direct gaps {m.get('feed', {}).get('direct_gaps')}")
    else:
        lines.append("manifest: none found next to the capture; the mode is taken from the records' source flags")
    if acq["degraded"]:
        lines.append("DEGRADED: results are not comparable to the 200 Hz FIFO qualification; contact_logic sample-count thresholds (3 samples persistence) "
                     "and the host IMPACT rule see this rate, not 200 Hz")
    return lines


def rate_labels(clip):
    """(label for the full-rate host IMPACT column, label for the 1/4-rate column) at the capture's own rate."""
    rates = [v["rate_hz"] for sp in clip.meta["acquisition"]["per_buffer"].values() for v in (sp["fifo"], sp["direct"]) if v.get("rate_hz")]
    hz = float(np.median(rates)) if rates else None
    return (f"{hz:.0f} Hz native", f"{hz / 4:.0f} Hz (every 4th)") if hz else ("native rate", "every 4th sample")


def candidates(clip, confirm_s=0.0, merge_s=0.4):
    """Times worth a look: detector events and host IMPACT pulses, merged within merge_s. [{t, detector, impact200, ...}]"""
    events = R.run_detector(clip, confirm_s)[0]
    items = [(e["onset_s"], "detector", e) for e in events] + [(x, "impact200", None) for x in R.host_impact(clip, 1)]
    items.sort(key=lambda x: x[0])
    out = []
    for t, who, e in items:
        if out and t - out[-1]["t"] < merge_s:
            out[-1][who] = True
            if e is not None:
                out[-1]["event"] = e
            continue
        out.append({"t": float(t), who: True, "event": e})
    return out


def write_template(path, clip, buffer="ring", window_s=1.0, confirm_s=0.0):
    """CSV with one empty row per candidate; the labeller fills `kind`, `group` and (for a contact) `truth`."""
    with open(path, "w", newline="") as handle:
        w = csv.DictWriter(handle, FIELDS)
        w.writeheader()
        for c in candidates(clip, confirm_s):
            w.writerow({"buffer": buffer, "kind": "", "group": "", "t0": round(max(c["t"] - window_s, 0.0), 3),
                        "t1": round(min(c["t"] + window_s, float(clip.t[-1])), 3), "truth": "",
                        "note": "detector" if c.get("detector") else "impact only"})


def read_labels(path):
    rows = []
    with open(path, newline="") as handle:
        for r in csv.DictReader(handle):
            if not (r.get("kind") or "").strip():
                continue                       # an unlabelled candidate is not scored
            kind = r["kind"].strip()
            if kind not in ("contact", "negative"):
                raise ValueError(f"kind must be contact or negative: {r}")
            row = {"buffer": r.get("buffer") or "ring", "kind": kind, "group": (r.get("group") or kind).strip(),
                   "t0": float(r["t0"]), "t1": float(r["t1"]), "note": r.get("note", "")}
            row["truth"] = [float(x) for x in (r.get("truth") or "").replace(";", " ").split()] if kind == "contact" else []
            if kind == "contact" and not row["truth"]:
                raise ValueError(f"a contact row needs its onset in `truth`: {r}")
            rows.append(row)
    return rows


def write_labels(path, rows):
    with open(path, "w", newline="") as handle:
        w = csv.DictWriter(handle, FIELDS)
        w.writeheader()
        for r in rows:
            w.writerow({**r, "truth": ";".join(str(x) for x in r.get("truth", [])) if isinstance(r.get("truth"), list) else r.get("truth", "")})


def score(clip, rows, confirm_s=0.0):
    """Run the detector and the host IMPACT rule once over the whole clip and score every labelled window.
    Returns (results, summary) where summary is contact_replay.summarize() (the table of scripts/contact_qualify.py)."""
    events = R.run_detector(clip, confirm_s)[0]
    imp200, imp50 = R.host_impact(clip, 1), R.host_impact(clip, 4)
    results = []
    for r in rows:
        group = r["group"] if r["kind"] == "negative" else "contact_" + r["group"] if r["group"] != "contact" else "contact"
        results.append(R.score_window(f"{r['buffer']}@{r['t0']:.2f}", group, r["kind"], r["t0"], r["t1"], r["truth"], events, imp200, imp50,
                                      {"note": r.get("note", "")}))
    return results, R.summarize(results)


def interactive(clip, cands, rows_out, window_s=1.0):
    """One figure per candidate; keys label it (c = contact: the next click sets the onset), n skips, q stops. Returns the labelled rows."""
    import matplotlib.pyplot as plt
    for c in cands:
        t0, t1 = max(c["t"] - window_s, 0.0), min(c["t"] + window_s, float(clip.t[-1]))
        sel = (clip.t >= t0) & (clip.t <= t1)
        fig, ax = plt.subplots(5, 1, sharex=True, figsize=(11, 9))
        t = clip.t[sel]
        for k, name in enumerate("xyz"):
            ax[0].plot(t, clip.acc[sel, k], label=f"a{name}")
        ax[0].set_ylabel("accel m/s^2")
        ax[1].plot(t, clip.gyro[sel, 2])
        ax[1].set_ylabel("gyro z rad/s")
        ax[2].plot(t, clip.wheel_v[sel], label="wheel")
        ax[2].plot(t, clip.cmd_v[sel], label="command")
        ax[2].set_ylabel("v m/s")
        ax[3].plot(t, clip.sonar[sel])
        ax[3].set_ylabel("sonar m")
        for a in ax:
            a.axvline(c["t"], color="r", lw=0.8)
            a.legend(loc="upper left") if a.get_legend_handles_labels()[0] else None
        ax[0].set_title(f"{c['t']:.2f} s  detector={bool(c.get('detector'))} impact={bool(c.get('impact200'))}   keys: " + " ".join(f"{k}={v}" for k, v in KEYS.items()) + "  n=skip q=quit")
        state = {"key": None, "onset": c["t"]}
        fig.canvas.mpl_connect("key_press_event", lambda e: (state.update(key=e.key), plt.close(fig)))
        fig.canvas.mpl_connect("button_press_event", lambda e: state.update(onset=e.xdata) if e.xdata is not None else None)
        plt.show()
        key = state["key"]
        if key == "q":
            break
        if key in KEYS:
            kind = "contact" if key == "c" else "negative"
            rows_out.append({"buffer": "ring", "kind": kind, "group": KEYS[key], "t0": round(t0, 3), "t1": round(t1, 3),
                             "truth": [round(float(state["onset"]), 3)] if kind == "contact" else [], "note": ""})
    return rows_out
