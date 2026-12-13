from contextlib import redirect_stderr, redirect_stdout
from dataclasses import asdict
from io import StringIO
import json
import math
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

from openmbot.explore import main, replay, run
from openmbot.sim import Robot, Room


_FIXTURE = json.loads((Path(__file__).parent / "fixtures" / "g2-room.json").read_text(encoding="utf-8"))


class ExplorationTests(unittest.TestCase):
    def test_controlled_room_geometry_echoes_recovery_and_stop(self):
        recording, grid = run()
        fixture = _FIXTURE
        self.assertEqual(recording["scenario"], fixture["scenario"])
        self.assertEqual(recording["room"], fixture["room"])
        frames = recording["frames"]
        self.assertEqual(len(frames), fixture["steps"] + 1)
        step_s = fixture["step_s"]
        for step, frame in enumerate(frames):
            with self.subTest(step=step):
                self.assertEqual(frame["observation"]["time_s"], step * step_s)
                if step != fixture["steps"]:
                    self.assertGreater(frame["command"]["duration_s"], step_s)
                    self.assertLessEqual(frame["command"]["duration_s"], 0.5)
        for step in fixture["missing_echo_steps"]:
            self.assertIsNone(frames[step]["observation"]["range_m"])
            self.assertEqual(frames[step]["command"]["linear_mps"], 0.0)

        start = fixture["recovery_start_step"]
        recovery = fixture["recovery_phases"]
        self.assertEqual([frame["command"]["phase"] for frame in frames[start:start + len(recovery)]], recovery)
        self.assertEqual(frames[start - 1]["command"]["phase"], "advance")
        self.assertEqual(frames[start]["observation"]["range_m"], 2.5)
        for wheel in ("left_encoder_rad", "right_encoder_rad"):
            self.assertEqual(frames[start - 1]["observation"][wheel], frames[start]["observation"][wheel])
        self.assertEqual(frames[start + len(recovery)]["command"]["phase"], "scan_missing_echo")
        self.assertEqual(frames[start + len(recovery) + 1]["command"]["phase"], "advance")
        self.assertEqual(frames[-1]["command"]["phase"], "stop")
        self.assertEqual(recording["stop"], {
            "reason": "step_limit", "time_s": fixture["stop_time_s"],
            "linear_mps": 0.0, "angular_rps": 0.0,
        })
        for witness in fixture["trajectory_witnesses"]:
            with self.subTest(witness=witness):
                pose = frames[witness["step"]]["pose"]
                for field in ("x_m", "y_m", "yaw_rad"):
                    self.assertAlmostEqual(pose[field], witness[field], places=9)
        data = grid.data()
        for witness in fixture["map_witnesses"]:
            with self.subTest(witness=witness):
                column = math.floor((witness["x_m"] - grid.origin_x_m) / grid.resolution_m)
                row = math.floor((witness["y_m"] - grid.origin_y_m) / grid.resolution_m)
                value = data[row * grid.width + column]
                if witness["evidence"] == "occupied":
                    self.assertGreaterEqual(value, 65)
                elif witness["evidence"] == "free":
                    self.assertTrue(0 <= value <= 35)
                else:
                    self.assertEqual(value, -1)

    def test_raw_json_replay_matches_live_grid_and_trajectory(self):
        recording, live_grid = run()
        copy = json.loads(json.dumps(recording, allow_nan=False))
        self.assertEqual(copy["version"], _FIXTURE["version"])
        expected_poses = [frame.pop("pose") for frame in copy["frames"]]
        # Replay reads the recorded raw observations directly and never restarts the simulator.
        with patch("openmbot.explore.Robot.connect", side_effect=AssertionError("replay started simulation")):
            poses, replay_grid = replay(copy)
        self.assertEqual([asdict(pose) for pose in poses], expected_poses)
        self.assertEqual(replay_grid.data(), live_grid.data())
        copy["version"] += 1
        with self.assertRaisesRegex(ValueError, "Unsupported OpenMBot exploration recording"):
            replay(copy)

    def test_cli_preserves_existing_recording_after_partial_write(self):
        def interrupted_dump(_recording, stream, **_kwargs):
            stream.write('{"format":')
            stream.flush()
            raise OSError("recording write interrupted")

        with TemporaryDirectory() as directory, redirect_stdout(StringIO()) as output:
            path = Path(directory) / "run.json"
            save = ["run", "--record", str(path)]
            self.assertEqual(main(save), 0)
            previous = path.read_bytes()

            with (
                patch("openmbot.explore.json.dump", side_effect=interrupted_dump),
                redirect_stderr(StringIO()) as errors,
                self.assertRaises(SystemExit) as failed,
            ):
                main(save + ["--steps", "1"])
            self.assertEqual(failed.exception.code, 2)
            self.assertIn("recording write interrupted", errors.getvalue())
            self.assertEqual(path.read_bytes(), previous)
            self.assertEqual(list(path.parent.iterdir()), [path])

            self.assertEqual(main(["replay", str(path)]), 0)
            self.assertIn(f"Replayed {_FIXTURE['steps'] + 1} observations", output.getvalue())
            self.assertEqual(main(save + ["--steps", "1"]), 0)
            self.assertEqual(len(json.loads(path.read_bytes())["frames"]), 2)

    def test_manual_stop_during_active_lease_leaves_replayable_recording(self):
        robot = Robot(room=Room(**_FIXTURE["room"]))
        stop_requested = False
        before = None

        def request_stop(grid, pose, sample):
            nonlocal before, stop_requested
            if sample.time_s == 5.0:
                before = robot.read()
                stop_requested = True

        with patch("openmbot.explore.Robot.connect", return_value=robot):
            recording, live_grid = run(view=request_stop, stop_requested=lambda: stop_requested)
        self.assertGreater(before.linear_mps, 0.0)
        self.assertEqual(recording["frames"][-1]["command"]["phase"], "stop")
        self.assertEqual(recording["stop"], {
            "reason": "manual_stop", "time_s": 5.0, "linear_mps": 0.0, "angular_rps": 0.0,
        })
        robot.advance(1.0)
        after = robot.read()
        self.assertEqual(after.left_encoder_rad, before.left_encoder_rad)
        self.assertEqual(after.right_encoder_rad, before.right_encoder_rad)
        poses, grid = replay(recording)
        self.assertEqual(asdict(poses[-1]), recording["frames"][-1]["pose"])
        self.assertEqual(grid.data(), live_grid.data())
