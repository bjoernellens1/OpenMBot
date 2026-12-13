"""Project observed QEMU latch values onto a diagnostic virtual robot."""

import math
import struct

from openmbot.sim import Robot, Snapshot


_FORWARD_MPS = 0.1
_MAX_OBSERVATION_S = 10.0
_MODEL_GUARD_S = 2 * _MAX_OBSERVATION_S


class WheelProjection:
    """Keep the previous output until another observation supplies a value."""

    def __init__(self, robot: Robot | None = None) -> None:
        self._robot = Robot() if robot is None else robot
        self._first_s: float | None = None
        self._last_s: float | None = None
        self._velocity = (0.0, 0.0)

    def observe(self, generation: int, time_s: float) -> Snapshot:
        if type(generation) is not int or generation < 0:
            raise ValueError("generation must be a nonnegative integer")
        return self._observe_velocity((_FORWARD_MPS if generation else 0.0, 0.0), time_s)

    def observe_setpoint(self, word: int, time_s: float) -> Snapshot:
        """Apply one observed word carrying signed mm/s and mrad/s setpoints."""
        if type(word) is not int or not 0 <= word <= 0xFFFFFFFF:
            raise ValueError("setpoint must be a 32-bit unsigned word")
        linear, angular = struct.unpack("<hh", word.to_bytes(4, "little"))
        return self._observe_velocity((linear / 1000, angular / 1000), time_s)

    def _observe_velocity(self, velocity: tuple[float, float], time_s: float) -> Snapshot:
        if not math.isfinite(time_s) or (self._last_s is not None and time_s < self._last_s):
            raise ValueError("observation timestamps must be finite and nondecreasing")
        if self._first_s is None:
            self._first_s = time_s
        if time_s - self._first_s > _MAX_OBSERVATION_S:
            raise ValueError(f"observations must fit in {_MAX_OBSERVATION_S:g} seconds")

        if self._last_s is not None:
            self._robot.advance(time_s - self._last_s)
        if velocity != self._velocity:
            if velocity == (0.0, 0.0):
                self._robot.stop()
            else:
                # The witness ends before this guard can stop the model.
                self._robot.command_velocity(*velocity, _MODEL_GUARD_S)
            self._velocity = velocity
        self._last_s = time_s
        return self.read()

    def read(self) -> Snapshot:
        return self._robot.read()
