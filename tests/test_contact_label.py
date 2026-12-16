"""Offline labelling and scoring of raw captures (openmbot/contact_label.py, scripts/contact_label.py), non-interactive path."""
import json
import subprocess
import sys
from pathlib import Path

import numpy as np
import pytest

from openmbot import contact_capture as cc, contact_label as L, contact_synth as S

ROOT = Path(__file__).resolve().parents[1]
LSB, GLSB = 4096.0, 65.5


def records_from(clip, lsb=LSB):
    n = len(clip.t)
    r = np.zeros(n, cc.RECORD)
    r["t_us"] = (clip.t * 1e6).astype(np.int64) + 5_000_000
    r["a"] = np.clip(np.round(clip.acc * lsb / L.G), -32768, 32767).astype(np.int16)
    r["g"] = np.round(np.degrees(clip.gyro) * GLSB).astype(np.int16)
    r["cmd_v"] = np.round(clip.cmd_v * 1000)
    r["cmd_w"] = np.round(clip.cmd_w * 1000)
    r["wheel_v"] = np.round(clip.wheel_v * 1000)
    r["wheel_w"] = np.round(clip.wheel_w * 1000)
    r["sonar_mm"] = np.clip(np.round(np.nan_to_num(clip.sonar) * 1000), 0, 65000)
    r["sonar_age_ms"] = np.clip(np.round(clip.sonar_age * 1000), 0, 65000)
    r["flags"] = cc.F_UP_VALID | cc.F_WHEEL_FRESH
    return r


@pytest.fixture(scope="module")
def capture(tmp_path_factory):
    """A hit at 0.3 m/s (sonar far), then a stretch over tile seams, joined into one stream like a real session would be."""
    hit = S.contact_clip(0.3, "frontal", "far", seed=1)
    seam = S.seam_clip(0.3, seed=1, duration=10.0)
    a, b = records_from(hit), records_from(seam)
    b["t_us"] += a["t_us"][-1] - b["t_us"][0] + 5000
    recs = np.concatenate([a, b])
    path = tmp_path_factory.mktemp("cap") / "cap.npz"
    np.savez_compressed(path, ring=recs)
    return path, hit.truth[0], float(len(hit.t) * S.DT)


def test_capture_becomes_a_clip_with_the_right_units(capture):
    clip = L.load_capture(capture[0])
    assert clip.meta["accel_lsb_per_g"] == LSB                       # inferred from the rest norm
    assert abs(np.median(np.linalg.norm(clip.acc, axis=1)) - L.G) < 0.3
    assert clip.t[0] == 0 and abs(np.median(np.diff(clip.t)) - S.DT) < 1e-6


def test_template_label_and_score_round_trip(capture, tmp_path):
    path, truth, split = capture
    clip = L.load_capture(path)
    csv_path = tmp_path / "labels.csv"
    L.write_template(csv_path, clip)
    text = csv_path.read_text().splitlines()
    assert text[0].startswith("buffer,kind,group,t0,t1,truth") and len(text) > 1
    assert L.read_labels(csv_path) == []                             # unlabelled candidates are ignored
    rows = [{"buffer": "ring", "kind": "contact", "group": "contact", "t0": truth - 1.0, "t1": truth + 1.5, "truth": [truth], "note": ""},
            {"buffer": "ring", "kind": "negative", "group": "seam", "t0": split + 1.0, "t1": split + 10.0, "truth": [], "note": ""}]
    L.write_labels(csv_path, rows)
    assert [r["kind"] for r in L.read_labels(csv_path)] == ["contact", "negative"]
    results, summary = L.score(clip, L.read_labels(csv_path))
    assert summary["contact"]["hit"] == 1 and summary["contact"]["miss"] == 0
    assert summary["seam"]["extra"] == 0 and summary["seam"]["impact200"]["extra"] > 0   # the bare IMPACT rule fires on seams
    assert 0.0 <= summary["contact"]["latency_ms"]["median"] <= 60


def test_command_line_score_prints_the_qualification_table(capture, tmp_path):
    path, truth, split = capture
    csv_path = tmp_path / "labels.csv"
    L.write_labels(csv_path, [{"buffer": "ring", "kind": "contact", "group": "contact", "t0": truth - 1.0, "t1": truth + 1.5,
                               "truth": [truth], "note": ""}])
    out = subprocess.run([sys.executable, str(ROOT / "scripts/contact_label.py"), "score", str(path), str(csv_path), "--json", str(tmp_path / "s.json")],
                         capture_output=True, text=True, check=True, timeout=120).stdout
    assert "| contact | 1 |" in out and "IMPACT 200 Hz" in out
    assert json.loads((tmp_path / "s.json").read_text())["summary"]["contact"]["hit"] == 1
    cand = subprocess.run([sys.executable, str(ROOT / "scripts/contact_label.py"), "candidates", str(path)], capture_output=True, text=True,
                          check=True, timeout=120).stdout
    assert "detector=True" in cand


def test_a_contact_row_without_an_onset_is_rejected(tmp_path):
    p = tmp_path / "l.csv"
    p.write_text("buffer,kind,group,t0,t1,truth,note\nring,contact,contact,1,2,,\n")
    with pytest.raises(ValueError):
        L.read_labels(p)
