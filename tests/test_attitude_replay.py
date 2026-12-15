"""C5 host replay comparator (scripts/attitude_replay.py): synthetic stationary->pitch 180 degree
fixture replayed through the native quaternion Mahony (host-compiled firmware/core/attitude_logic.c)
and the built-in causal BasicVQF, plus timing-gap segmentation and input rejection. Host CPU only;
`python3 tests/test_attitude_replay.py` prints the coverage/timing/error table."""
import json
import math
import pathlib
import sys

import pytest

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1]))  # direct `python3 tests/...` runs
from scripts import attitude_replay as ar  # noqa: E402

DT = 0.005  # 200 Hz, the replay period of the fixture


def truth_at(t):
    """Stationary 0..1 s, pitch ramp to 180 degrees over 1..4 s (pi/3 rad/s about body y), then held.
    Returns the truth quaternion (body FLU to local FLU, same convention as attitude_t.q) and the
    body rate."""
    if t < 1.0:
        theta, rate = 0.0, 0.0
    elif t < 4.0:
        theta, rate = math.pi * (t - 1.0) / 3.0, math.pi / 3.0
    else:
        theta, rate = math.pi, 0.0
    return (math.cos(theta / 2.0), 0.0, math.sin(theta / 2.0), 0.0), (0.0, rate, 0.0)


def fixture_lines(duration=6.0, noise_g=0.005, seed=7):
    import random
    rng = random.Random(seed)
    lines = []
    for i in range(int(duration / DT)):
        t = i * DT
        quat, rate = truth_at(t)
        accel = [c + rng.gauss(0.0, noise_g) for c in ar.up_from_quat(quat)]
        row = {"t_us": int(round(t * 1e6)), "accel_g": accel, "gyro_rad_s": list(rate), "truth_quat": list(quat)}
        if rate == 0.0 and t >= 4.5:  # at rest before the ramp and after the hold
            row["still"] = True
            row["v_mps"] = 0.0
        lines.append(json.dumps(row))
    return "\n".join(lines)


@pytest.fixture(scope="module")
def lib():
    if ar.compiler() is None:
        pytest.skip("no C compiler")
    return ar.build_mahony()


@pytest.fixture(scope="module")
def report(lib):
    return ar.replay(ar.load_samples(fixture_lines()), lib=lib)


def test_replay_covers_the_fixture_and_reports_estimator(report):
    assert report.samples == int(6.0 / DT)
    assert report.duration_s == pytest.approx(6.0 - DT)
    assert report.segments == [(0, report.samples - 1)]
    assert report.gaps == []
    assert report.truths_present
    assert [e.name for e in report.estimators] == ["mahony"]
    for est in report.estimators:
        assert est.samples == report.samples
        assert est.host_s > 0.0  # host-only wall time of the replay loop


def test_mahony_tracks_stationary_to_180_degree_pitch_within_a_few_degrees(report):
    mahony = next(e for e in report.estimators if e.name == "mahony")
    e = mahony.errors
    # The gyro carries the 60 deg/s ramp (the innovation gate passes), so the quaternion error
    # stays bounded through the whole inversion; only accel noise perturbs it.
    assert e["geodesic_max_deg"] < 6.0, e
    assert e["gravity_rms_deg"] < 2.0, e
    assert e["gravity_max_deg"] < 6.0, e


@pytest.mark.parametrize("backend", ["basic", "full"])
def test_upstream_vqf_runs_on_the_same_samples(lib, backend):
    pytest.importorskip("vqf")
    samples = ar.load_samples(fixture_lines())
    est = ar.replay(samples, vqf_backend=backend, lib=lib).estimators[1]
    assert est.name == f"{backend}_vqf"
    assert est.samples == len(samples)
    assert est.errors["gravity_rms_deg"] < 5.0
    with pytest.raises(ar.ReplayError, match="uniformly sampled"):
        ar.replay(samples[:20] + samples[21:], vqf_backend=backend, lib=lib)


def test_timing_gap_segments_the_replay(lib):
    lines = fixture_lines().splitlines()
    cut = len(lines) // 2
    gapped = "\n".join(lines[:cut] + lines[cut + 5:])  # drop 5 samples: a 25 ms hole is within ATT_MAX_DT_S
    assert ar.segment(ar.load_samples(gapped), ar.ATT_MAX_DT_S)[1] == []
    # 1 s hole (plus the 5 deleted samples): above the 0.2 s firmware window, so it segments.
    shifted = [json.dumps(dict(json.loads(l), t_us=json.loads(l)["t_us"] + 1_000_000)) for l in lines[cut + 5:]]
    gapped = "\n".join(lines[:cut] + shifted)
    samples = ar.load_samples(gapped)
    rep = ar.replay(samples, lib=lib)
    assert len(rep.segments) == 2
    assert rep.segments[0][0] == 0 and rep.segments[-1][1] == rep.samples - 1
    assert len(rep.gaps) == 1 and rep.gaps[0][1] == pytest.approx(1.0 + 6 * DT, abs=1e-6)
    with pytest.raises(ar.ReplayError, match="timing gap"):
        ar.replay(samples, reject_gaps=True, lib=lib)


def test_bad_samples_are_rejected():
    good = json.loads(fixture_lines().splitlines()[0])
    with pytest.raises(ar.ReplayError, match="strictly after"):
        ar.load_samples(json.dumps(good) + "\n" + json.dumps(good))
    row = dict(good, t_us=good["t_us"] - 1)
    with pytest.raises(ar.ReplayError, match="strictly after"):
        ar.load_samples(json.dumps(good) + "\n" + json.dumps(row))
    for bad in (dict(good, accel_g=[0.0, 0.0]), dict(good, accel_g="flat"), dict(good, t_us=good["t_us"] * 1.0),
                dict(good, truth_quat=[0.5, 0.5, 0.5, 0.5, 0.5])):
        with pytest.raises(ar.ReplayError):
            ar.load_samples(json.dumps(bad))


def test_without_truth_no_errors_are_reported(lib):
    lines = [json.dumps({k: v for k, v in json.loads(l).items() if k != "truth_quat"})
             for l in fixture_lines(duration=1.0).splitlines()]
    rep = ar.replay(ar.load_samples("\n".join(lines)), lib=lib)
    assert not rep.truths_present
    for est in rep.estimators:
        assert est.errors is None
        assert any("never compared" in line for line in ar.report_lines(rep))


if __name__ == "__main__":
    rep = ar.replay(ar.load_samples(fixture_lines()), with_vqf=True)
    print("\n".join(ar.report_lines(rep)))