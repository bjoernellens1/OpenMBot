"""Controlled-room exploration and raw telemetry replay using the simulator."""

import argparse
from collections.abc import Callable
from dataclasses import asdict, dataclass, replace
import json
import math
import os
from pathlib import Path
import signal
import stat
import sys
from tempfile import NamedTemporaryFile
import time

from .mapping import Calibration, Mapper, Observation, OccupancyGrid, Pose
from .sim import Robot, Room, Snapshot


_ROOM = Room(min_x_m=-3.4, max_x_m=1.2, min_y_m=-1.2, max_y_m=1.2)
_GRID = dict(width=29, height=17, resolution_m=0.2, origin_x_m=-3.8, origin_y_m=-1.7)
_FORMAT = "openmbot.exploration"
_VERSION = 1
_STEP_S = 0.25
_LEASE_S = 0.5
_TURN_RPS = math.pi / 2
_SCAN_STEPS = 16
_REVERSE_STEPS = 2
_RECOVERY_TURN_STEPS = 4
_DEFAULT_STEPS = 96


@dataclass(frozen=True)
class _Command:
    phase: str
    linear_mps: float = 0.0
    angular_rps: float = 0.0
    duration_s: float = _LEASE_S


class _Explorer:
    def __init__(self):
        self._scan_steps = _SCAN_STEPS
        self._recovery_steps = 0
        self._previous = None

    def _choose(self, sample: Observation) -> _Command:
        if self._scan_steps:
            self._scan_steps -= 1
            return _Command("scan", angular_rps=_TURN_RPS)

        if self._previous is not None:
            previous_sample, previous_command = self._previous
            wheel_changes = (
                sample.left_encoder_rad - previous_sample.left_encoder_rad,
                sample.right_encoder_rad - previous_sample.right_encoder_rad,
            )
            if previous_command.phase == "advance" and max(map(abs, wheel_changes)) < 0.1:
                self._recovery_steps = _REVERSE_STEPS + _RECOVERY_TURN_STEPS

        if self._recovery_steps:
            self._recovery_steps -= 1
            if self._recovery_steps >= _RECOVERY_TURN_STEPS:
                return _Command("recover_reverse", linear_mps=-0.2)
            return _Command("recover_turn", angular_rps=_TURN_RPS)

        if sample.range_m is None:
            return _Command("scan_missing_echo", angular_rps=_TURN_RPS)
        if sample.range_m <= 0.25:
            return _Command("scan_near_wall", angular_rps=_TURN_RPS)
        return _Command("advance", linear_mps=0.25)

    def command(self, sample: Observation) -> _Command:
        command = self._choose(sample)
        self._previous = (sample, command)
        return command


def _observe(snapshot: Snapshot, step: int) -> Observation:
    sample = Observation.from_snapshot(snapshot)
    # Model a brief false long echo near the east wall and a dropout after recovery.
    if 32 <= step <= 35:
        return replace(sample, range_m=2.5)
    if step == 41:
        return replace(sample, range_m=None)
    return sample


def run(
    steps: int = _DEFAULT_STEPS,
    *,
    view: Callable[[OccupancyGrid, Pose, Observation], None] | None = None,
    stop_requested: Callable[[], bool] = lambda: False,
) -> tuple[dict, OccupancyGrid]:
    """Return the recording and final grid. A view can display the map between motion steps."""
    if steps < 0:
        raise ValueError("Steps must be nonnegative")
    calibration = Calibration()
    mapper = Mapper(**_GRID, calibration=calibration)
    controller = _Explorer()
    robot = Robot.connect(room=_ROOM)
    frames = []
    reason = "step_limit"
    try:
        for step in range(steps + 1):
            sample = _observe(robot.read(), step)
            pose = mapper.update(sample)
            if view is not None and step < steps and not stop_requested():
                view(mapper.grid, pose, sample)
            if stop_requested():
                reason = "manual_stop"
            if reason == "manual_stop" or step == steps:
                command = _Command("stop", duration_s=0.0)
            else:
                command = controller.command(sample)
            frames.append({
                "observation": asdict(sample), "pose": asdict(pose), "command": asdict(command),
            })
            if command.phase == "stop":
                break
            robot.command_velocity(command.linear_mps, command.angular_rps, command.duration_s)
            robot.advance(_STEP_S)
    finally:
        robot.stop()
    stopped = robot.read()
    return {
        "format": _FORMAT,
        "version": _VERSION,
        "source": "simulation",
        "scenario": "controlled-room-v1",
        "room": asdict(_ROOM),
        "calibration": asdict(calibration),
        "grid": _GRID.copy(),
        "frames": frames,
        "stop": {
            "reason": reason, "time_s": stopped.time_s,
            "linear_mps": stopped.linear_mps, "angular_rps": stopped.angular_rps,
        },
    }, mapper.grid


def replay(recording: dict) -> tuple[tuple[Pose, ...], OccupancyGrid]:
    """Rebuild the trajectory and grid from the recorded observations."""
    if not isinstance(recording, dict) or (recording.get("format"), recording.get("version")) != (
        _FORMAT, _VERSION,
    ):
        raise ValueError("Unsupported OpenMBot exploration recording")
    mapper = Mapper(**recording["grid"], calibration=Calibration(**recording["calibration"]))
    poses = tuple(mapper.update(Observation(**frame["observation"])) for frame in recording["frames"])
    if not poses:
        raise ValueError("Exploration recording has no observations")
    return poses, mapper.grid


def _save_recording(path: Path, recording: dict) -> None:
    """Publish the complete recording after the temporary file closes successfully."""
    try:
        mode = path.stat().st_mode
    except FileNotFoundError:
        if path.is_symlink():
            _save_recording(path.parent / path.readlink(), recording)
            return
        path.parent.stat()
        mode = None
    else:
        if not stat.S_ISREG(mode):
            raise OSError(f"Recording destination is not a regular file: {path}")
        if not os.access(path, os.W_OK):
            raise PermissionError(f"Recording destination is not writable: {path}")
        path = Path(os.path.realpath(path, strict=True))

    temporary = None
    try:
        with NamedTemporaryFile(mode="w", encoding="utf-8", dir=path.parent,
                                prefix=".openmbot-", delete=False) as stream:
            temporary = Path(stream.name)
            json.dump(recording, stream, allow_nan=False)
            stream.write("\n")
        if mode is not None:
            temporary.chmod(stat.S_IMODE(mode))
        temporary.replace(path)
        temporary = None
    finally:
        if temporary is not None:
            temporary.unlink(missing_ok=True)


def _render(grid: OccupancyGrid, pose: Pose) -> str:
    values = grid.data()
    robot_column = math.floor((pose.x_m - grid.origin_x_m) / grid.resolution_m)
    robot_row = math.floor((pose.y_m - grid.origin_y_m) / grid.resolution_m)
    rows = []
    for row in reversed(range(grid.height)):
        cells = []
        for column in range(grid.width):
            value = values[row * grid.width + column]
            if (column, row) == (robot_column, robot_row):
                cells.append("@@")
            elif value == -1:
                cells.append("  ")
            elif value >= 65:
                cells.append("##")
            elif value <= 35:
                cells.append("..")
            else:
                cells.append("??")
        rows.append("|" + "".join(cells) + "|")
    return "\n".join(rows)


def _display(grid, pose, message):
    print(message)
    print(_render(grid, pose))
    print("@@ robot   ## occupied   .. free   ?? uncertain   blank unknown", flush=True)


def _live_view(grid, pose, sample):
    if sys.stdout.isatty():
        print("\033[2J\033[H", end="")
    echo = "missing echo" if sample.range_m is None else f"range {sample.range_m:.2f} m"
    _display(grid, pose, f"{sample.time_s:5.2f} s   {echo}   Ctrl-C to stop")
    time.sleep(_STEP_S)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest="action", required=True)
    run_parser = commands.add_parser("run", help="explore the simulated room")
    run_parser.add_argument("--record", type=Path, help="write a versioned JSON recording")
    run_parser.add_argument("--steps", type=int, default=_DEFAULT_STEPS, help="limit simulation steps")
    run_parser.add_argument("--live", action="store_true", help="show the map at simulation speed")
    replay_parser = commands.add_parser("replay", help="rebuild the saved trajectory and map")
    replay_parser.add_argument("recording", type=Path)
    args = parser.parse_args(argv)

    stopping = False

    def request_stop(*_):
        nonlocal stopping
        stopping = True

    try:
        if args.action == "replay":
            recording = json.loads(args.recording.read_text(encoding="utf-8"))
            poses, grid = replay(recording)
            _display(grid, poses[-1], f"Replayed {len(poses)} observations")
        else:
            previous_handler = signal.signal(signal.SIGINT, request_stop)
            try:
                recording, grid = run(
                    args.steps, view=_live_view if args.live else None, stop_requested=lambda: stopping,
                )
                if args.record is not None:
                    _save_recording(args.record, recording)
            finally:
                signal.signal(signal.SIGINT, previous_handler)
            stop = recording["stop"]
            pose = Pose(**recording["frames"][-1]["pose"])
            _display(grid, pose, f"Stopped at {stop['time_s']:.2f} s ({stop['reason']})")
    except (KeyError, OSError, TypeError, ValueError) as error:
        parser.error(str(error))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
