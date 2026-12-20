"""Call the firmware's native turn and attitude kernels in the Gazebo bench."""

import ctypes as C


class NativeTurn:
    def __init__(self, path):
        library = C.CDLL(str(path))
        library.gazebo_turn_size.restype = C.c_size_t
        library.gazebo_turn_size.argtypes = []
        library.gazebo_turn_reset.argtypes = [C.c_void_p]
        library.gazebo_turn_reset.restype = None
        library.gazebo_turn_step.restype = C.c_float
        library.gazebo_turn_step.argtypes = [C.c_void_p, *([C.POINTER(C.c_float)] * 2), *([C.c_float] * 6)]
        self._data = C.create_string_buffer(library.gazebo_turn_size())
        self._reset = library.gazebo_turn_reset
        self._step = library.gazebo_turn_step
        self._last_stamp = None
        self.reset()

    def reset(self):
        self._reset(self._data)
        self._last_stamp = None

    def update(self, now, linear, yaw_rate, dt, imu, wheel_speed):
        stamp, (accel, gyro) = imu
        if self._last_stamp is None:
            elapsed = dt
        else:
            elapsed = max(0.0, stamp - self._last_stamp)
        self._last_stamp = stamp
        vector = C.c_float * 3
        return float(self._step(self._data, vector(*accel), vector(*gyro), wheel_speed, linear,
                                yaw_rate, elapsed, dt, now - stamp))
