"""Event layer on the synthetic session: impacts, stall, slip, stuck, lifted, line crossing, floor type."""
import numpy as np
import pytest

from openmbot import sensor_events as E
from openmbot import sensor_features as F
from openmbot.sensor_synth import AUDIO_ONLY, BASE_US, IMPACTS, IMU_ONLY, make_session


def rel_s(event):
    return (event.t_us - BASE_US) / 1e6


@pytest.fixture(scope="module", params=[0, 1, 2])
def run(request):
    data = make_session(seed=request.param)
    return data, E.analyze(data)


def test_impact_precision_and_recall_for_fused_events(run):
    data, analysis = run
    strong = [rel_s(e) for e in analysis.of(E.IMPACT) if e.confidence >= 0.7]
    truth = sorted(IMPACTS)
    matched = [t for t in truth if any(abs(s - t) < 0.05 for s in strong)]
    false = [s for s in strong if not any(abs(s - t) < 0.05 for t in truth)]
    assert len(matched) / len(truth) >= 0.85       # recall
    assert len(strong) - len(false) >= 0.9 * len(strong)   # precision
    assert not false


def test_single_sensor_impacts_are_weaker(run):
    _, analysis = run
    impacts = {round(rel_s(e), 1): e for e in analysis.of(E.IMPACT)}
    for t in AUDIO_ONLY:
        e = impacts[round(t, 1)]
        assert e.sources == ("audio",) and e.confidence < 0.5
    for t in IMU_ONLY:
        e = impacts[round(t, 1)]
        assert e.sources == ("imu",) and 0.4 < e.confidence < 0.7
    assert len(analysis.of(E.IMPACT)) == len(IMPACTS) + len(AUDIO_ONLY) + len(IMU_ONLY)


def test_audio_latency_is_estimated_from_coincident_pairs(run):
    data, analysis = run
    assert analysis.features["audio_lag_s"] == pytest.approx(data.meta["truth"]["audio_latency_s"], abs=0.008)


def test_stall_found_once_with_audio_evidence(run):
    _, analysis = run
    stalls = analysis.of(E.STALL)
    assert len(stalls) == 1
    s = stalls[0]
    assert 25.5 < rel_s(s) < 27.5 and s.data["duration_s"] > 3.0
    assert s.confidence >= 0.9 and {"pitch_drop", "broadband_strain"} <= set(s.sources)


def test_stall_confidence_is_lower_without_audio(run):
    data, _ = run
    muted = make_session(seed=0)
    muted.audio = muted.audio[:0]
    only_wheels = E.analyze(muted).of(E.STALL)
    assert len(only_wheels) == 1 and only_wheels[0].confidence < 0.7


def test_slip_stuck_lifted_in_their_windows_only(run):
    _, analysis = run
    for kind, (lo, hi) in ((E.SLIP, (60, 65)), (E.STUCK, (44, 48)), (E.LIFTED, (52, 58))):
        found = analysis.of(kind)
        assert len(found) == 1, kind
        assert lo - 1 < rel_s(found[0]) < hi, kind
    assert analysis.of(E.LIFTED)[0].data["tilt_deg"] > 20
    assert analysis.of(E.STUCK)[0].data["tilt_deg"] < 5


def test_normal_driving_and_spinning_raise_no_fault(run):
    _, analysis = run
    for e in analysis.events:
        if e.kind in (E.STALL, E.SLIP, E.STUCK, E.LIFTED, E.STRAIN):
            t = rel_s(e)
            assert not (4 < t < 24) and not (34 < t < 43) and not (65 < t < 70), (e.kind, t)


def test_line_crossings_give_the_line_angle(run):
    _, analysis = run
    lines = analysis.of(E.LINE_CROSSING)
    assert len(lines) == 2
    assert rel_s(lines[0]) == pytest.approx(8.0, abs=0.1) and lines[0].data["angle_rad"] == pytest.approx(0.20, abs=0.03)
    assert rel_s(lines[1]) == pytest.approx(40.0, abs=0.1) and lines[1].data["angle_rad"] == pytest.approx(-0.15, abs=0.03)
    assert all(e.confidence > 0.8 and e.data["spots"] == 4 for e in lines)


def test_one_floor_change_near_the_boundary(run):
    _, analysis = run
    floors = analysis.of(E.FLOOR_TYPE)
    assert len(floors) == 1
    assert 33 <= rel_s(floors[0]) <= 36 and floors[0].data["step_db"] > 8


def test_events_are_sorted_and_cost_table_covers_every_kind(run):
    _, analysis = run
    times = [e.t_us for e in analysis.events]
    assert times == sorted(times)
    kinds = {E.IMPACT, E.STALL, E.STRAIN, E.SLIP, E.STUCK, E.LIFTED, E.LINE_CROSSING, E.FLOOR_TYPE}
    assert kinds == set(E.EVENT_COST)
    assert all(c["device"] in (True, False) and c["mips"] > 0 and c["how"] for c in E.EVENT_COST.values())


def test_imu_only_session_still_reports_impacts():
    data = make_session(seed=0)
    data.audio = data.audio[:0]
    analysis = E.analyze(data)
    imu_impacts = [rel_s(e) for e in analysis.of(E.IMPACT)]
    assert all(any(abs(s - t) < 0.05 for s in imu_impacts) for t in IMPACTS)
    assert all(e.sources == ("imu",) for e in analysis.of(E.IMPACT))


def test_quiet_session_has_no_events():
    data = make_session(seed=3)
    keep = data.imu_t_us < BASE_US + 3.5e6    # the first idle seconds only
    data.imu_t_us, data.imu_acc, data.imu_gyro = data.imu_t_us[keep], data.imu_acc[keep], data.imu_gyro[keep]
    data.audio = data.audio[:int(3.5 * 16000)]
    for name in ("wheel", "sonar", "colour", "cmd"):
        k = getattr(data, name + "_t_us") < BASE_US + 3.5e6
        for attr in [a for a in vars(data) if a.startswith(name + "_") or a == name]:
            setattr(data, attr, getattr(data, attr)[k])
    assert E.analyze(data).events == []


def test_analysis_is_deterministic():
    a = E.analyze(make_session(seed=5))
    b = E.analyze(make_session(seed=5))
    assert [(e.t_us, e.kind, e.confidence) for e in a.events] == [(e.t_us, e.kind, e.confidence) for e in b.events]
