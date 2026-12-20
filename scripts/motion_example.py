"""Run the same sensing, turn and stop calls on each software backend."""

from dataclasses import asdict, replace
import json
from math import isfinite

from openmbot import Robot, SensorSample
from openmbot.sim import Room
from scripts.virtual_f3_motion import MotionFixture


_TURN_RAD_S = 1.5
_LEASE_S = 0.3
_TURN_S = 0.04


def exercise_turn(robot, advance, *, read_sample=None) -> tuple[SensorSample, SensorSample]:
    """Read sensors, observe part of a finite turn, then stop and read again."""
    read = robot.read_sensors if read_sample is None else read_sample
    before = read()
    robot.command_velocity(0.0, _TURN_RAD_S, _LEASE_S)
    try:
        advance(_TURN_S)
    finally:
        robot.stop()
    after = read()

    for sample in (before, after):
        values = (sample.left_encoder_rad, sample.right_encoder_rad, sample.range_m, sample.timestamp_s)
        if any(value is None or not isfinite(value) for value in values):
            raise RuntimeError(f"turn example requires valid wheel angles and range: {sample}")
    if after.clock_domain != before.clock_domain or after.timestamp_s < before.timestamp_s:
        raise RuntimeError("turn example changed clock domains or moved its timestamp backwards")
    if not (after.left_encoder_rad < before.left_encoder_rad
            and after.right_encoder_rad > before.right_encoder_rad):
        raise RuntimeError("the turn did not move the observed wheel angles in opposite directions")
    return before, after


def _software_result(robot, model):
    before, after = exercise_turn(robot, model.advance)
    stopped = model.read()
    stopped_rates = [stopped.left_wheel_rad_s, stopped.right_wheel_rad_s]
    if stopped_rates != [0.0, 0.0]:
        raise RuntimeError("explicit stop left a wheel moving")
    model.advance(_LEASE_S)
    later = model.read()
    if later != replace(stopped, time_s=later.time_s):
        raise RuntimeError("the stopped robot moved during the follow-up step")
    return {"before": asdict(before), "after": asdict(after), "wheel_rates_at_stop_rad_s": stopped_rates}


def software_examples():
    """Run the example on direct simulation and the synthetic stock F3 fixture."""
    room = Room(max_x_m=1.5)
    simulator = Robot(room=room)
    simulated = _software_result(simulator, simulator)

    fixture = MotionFixture(Robot(room=room))
    port, session, client = fixture.connect()
    try:
        fixture.armed_port = port
        stock = _software_result(client, fixture.robot)
    finally:
        session.close()
    return {"simulator": simulated, "stock_f3_fixture": stock}


if __name__ == "__main__":
    print(json.dumps(software_examples(), indent=2, allow_nan=False))
