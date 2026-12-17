import json

import pytest

from sim.gazebo.grip_compare import collect, regressions, table


def test_collect_scores_a_numbered_trial_and_rejects_an_incomplete_one(tmp_path):
    name = "t-office-1301-reversal_split-adaptive1"
    lane = "reversal_split"
    log = tmp_path / f"{name}.log"
    log.write_text(json.dumps({lane: {
        "chassis_travel_m": 1.0, "peak_abs_chassis_m_s": 0.5, "peak_nose_up_deg": 0.0,
        "wheel_slip_p95_m_s": 0.02, "yaw_net_deg": -8.0,
    }}))

    with pytest.raises(ValueError, match="incomplete trial"):
        collect(tmp_path)

    trace = tmp_path / f"{name}.jsonl"
    with trace.open("w") as stream:
        def record(kind, t, value):
            stream.write(json.dumps({"kind": kind, "t": t, "value": value}) + "\n")

        record("segment", 0.0, lane)
        record("command", 0.0, [0.5, 0.0])
        record("command", 2.0, [0.0, 0.0])
        for i in range(21):
            t = i / 10
            record("truth", t, [0.5 * t, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0])
            record("imu", t, [[0.0, 0.0, 9.81], [0.0, 0.0, 0.0]])
            record("wheels", t, [[1.0, 1.0], [1.0, 1.0]])

    groups = collect(tmp_path)
    row, = groups[(lane, "office", "adaptive")]
    assert row["steady"] == pytest.approx(0.5)
    assert row["yaw_mismatch_rms"] == 0.0 and row["yaw_net_deg"] == 8.0
    assert "| office | adaptive | 1 |" in table(groups, [lane], ["office"], ["adaptive"])
    assert regressions(groups, [lane], ["office"], "adaptive") == []
