"""Project observed QEMU latch values onto a diagnostic virtual robot."""

import math

from openmbot.sim import Robot, Snapshot


_FORWARD_MPS = 0.1
_MAX_OBSERVATION_S = 10.0
_MODEL_GUARD_S = 2 * _MAX_OBSERVATION_S


class WheelProjection:
    """Keep the previous output until another observation supplies a value."""

    def __init__(self) -> None:
        self._robot = Robot()
        self._first_s: float | None = None
        self._last_s: float | None = None
        self._active = False

    def observe(self, generation: int, time_s: float) -> Snapshot:
        if type(generation) is not int or generation < 0:
            raise ValueError("generation must be a nonnegative integer")
        if not math.isfinite(time_s) or (self._last_s is not None and time_s < self._last_s):
            raise ValueError("observation timestamps must be finite and nondecreasing")
        if self._first_s is None:
            self._first_s = time_s
        if time_s - self._first_s > _MAX_OBSERVATION_S:
            raise ValueError(f"observations must fit in {_MAX_OBSERVATION_S:g} seconds")

        if self._last_s is not None:
            self._robot.advance(time_s - self._last_s)
        active = generation > 0
        if active and not self._active:
            # The witness ends before this guard or the room wall can stop the model.
            self._robot.command_velocity(_FORWARD_MPS, 0.0, _MODEL_GUARD_S)
        elif not active and self._active:
            self._robot.stop()
        self._active = active
        self._last_s = time_s
        return self.read()

    def read(self) -> Snapshot:
        return self._robot.read()
