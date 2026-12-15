"""Host side of the motion control tuning: parameters over MAVLink PARAM_*, and the supervised recording.

Works on an open `MavlinkRobot` session (signed commands, docs/MAVLINK.md). The firmware refuses PARAM_SET
while any controller owns motion and for unsigned messages; "CTL_SAVE" = 1 stores the set in NVS and
"CTL_RESET" = 1 restores the defaults (docs/CONTROL.md "Parameters").
"""

from __future__ import annotations

import math
import threading
import time

import numpy as np
from pymavlink.dialects.v20 import common as mavlink

from . import control_id as cid
from .mavlink_robot import ROBOT_COMPONENT, ROBOT_SYSTEM

WHEEL_RADIUS_M = 0.0325   # native_mavlink.c converts the encoder angle to a distance with this radius
MODE_RAW = 0              # CTL_MODE: no profile, no feedforward, no loops (the legacy conversion)


class ParamError(RuntimeError):
    pass


def _name(raw) -> str:
    return raw.decode() if isinstance(raw, (bytes, bytearray)) else str(raw)


class ControlLink:
    """Parameter access and stream capture on one MavlinkRobot session."""

    def __init__(self, robot):
        self.robot = robot
        self._parser = mavlink.MAVLink(None)
        self._parser.robust_parsing = True
        self._cond = threading.Condition()
        self.params: dict[str, float] = {}
        self._wheel, self._pose, self._gyro, self._att = [], [], [], []
        self._record = False
        self._previous_tap = robot.on_datagram
        robot.on_datagram = self._tap

    def close(self):
        if self.robot.on_datagram == self._tap:
            self.robot.on_datagram = self._previous_tap

    # ---------------------------------------------------------------- stream
    def _tap(self, datagram, receipt_s):
        for message in self._parser.parse_buffer(datagram) or []:
            kind = message.get_type()
            if kind == "PARAM_VALUE":
                with self._cond:
                    self.params[_name(message.param_id).rstrip("\x00")] = float(message.param_value)
                    self._cond.notify_all()
            elif self._record and kind == "WHEEL_DISTANCE" and message.count >= 2:
                # distance = angle_rad * 0.0325 (native_mavlink.c); the firmware angle is whole degrees
                deg = [d / WHEEL_RADIUS_M * 180.0 / math.pi for d in message.distance[:2]]
                self._wheel.append((self._host_time(message.time_usec, receipt_s), deg[0], deg[1]))
            elif self._record and kind == "ODOMETRY":
                w, _, _, z = message.q
                yaw = -2.0 * math.atan2(z, w)   # LOCAL_FRD, yaw clockwise: back to counter-clockwise
                self._pose.append((self._host_time(message.time_usec, receipt_s), message.x, -message.y, yaw))
            elif self._record and kind == "SCALED_IMU":
                self._gyro.append((self._host_time(message.time_boot_ms * 1000, receipt_s), -message.zgyro / 1000.0))
            elif self._record and kind == "ATTITUDE":
                self._att.append((receipt_s, message.roll, message.pitch))

    def _host_time(self, device_us, receipt_s):
        sync = self.robot.clock_sync
        return sync.device_to_host(device_us) if sync.ready else receipt_s

    # ---------------------------------------------------------------- parameters
    def _send(self, message):
        self.robot._send(message)  # signs under the session's lock

    def param_get(self, name: str, timeout_s: float = 1.0) -> float:
        deadline = time.monotonic() + timeout_s
        with self._cond:
            self.params.pop(name, None)
        while time.monotonic() < deadline:
            self._send(self.robot._mav.param_request_read_encode(ROBOT_SYSTEM, ROBOT_COMPONENT,
                                                                 name.encode(), -1))
            with self._cond:
                self._cond.wait_for(lambda: name in self.params, 0.25)
                if name in self.params:
                    return self.params[name]
        raise ParamError(f"no PARAM_VALUE for {name}")

    def param_set(self, name: str, value: float, timeout_s: float = 1.5) -> float:
        """Set and read back; raises ParamError when the robot keeps another value (refused: motion owner,
        range, unsigned) so the caller never assumes a write that did not happen."""
        deadline = time.monotonic() + timeout_s
        with self._cond:
            self.params.pop(name, None)
        while time.monotonic() < deadline:
            self._send(self.robot._mav.param_set_encode(ROBOT_SYSTEM, ROBOT_COMPONENT, name.encode(), float(value),
                                                        mavlink.MAV_PARAM_TYPE_REAL32))
            with self._cond:
                self._cond.wait_for(lambda: name in self.params, 0.3)
                if name in self.params:
                    got = self.params[name]
                    if name in ("CTL_SAVE", "CTL_RESET"):
                        if got != 1.0:
                            raise ParamError(f"{name} failed on the robot")
                        return got
                    if abs(got - float(value)) > 1e-5 * max(1.0, abs(value)):
                        raise ParamError(f"robot refused {name}={value} (keeps {got}); see its STATUSTEXT")
                    return got
        raise ParamError(f"no PARAM_VALUE for {name}")

    def param_list(self, timeout_s: float = 2.0) -> dict[str, float]:
        with self._cond:
            self.params.clear()
        self._send(self.robot._mav.param_request_list_encode(ROBOT_SYSTEM, ROBOT_COMPONENT))
        deadline = time.monotonic() + timeout_s
        last = -1
        while time.monotonic() < deadline:
            with self._cond:
                self._cond.wait(0.2)
                if len(self.params) == last and last > 0:
                    break
                last = len(self.params)
        with self._cond:
            return dict(self.params)

    def apply(self, params: dict, save: bool = True) -> dict:
        """Write every parameter (CTL_MODE last, so a half-applied set never enables the loops) and store them."""
        order = sorted(params, key=lambda k: k == "CTL_MODE")
        for name in order:
            self.param_set(name, params[name])
        if save:
            self.param_set("CTL_SAVE", 1.0)
        return {name: self.params[name] for name in order}

    # ---------------------------------------------------------------- recording
    def record_plan(self, plan, *, log=print, sleep=time.sleep, clock=time.monotonic) -> cid.Trace:
        """Run the supervised plan with CTL_MODE=0 and return the recorded trace. The caller supervises the robot
        (stand or floor as the plan says); any exception or Ctrl-C stops it and restores the mode."""
        robot = self.robot
        original = self.param_get("CTL_MODE")
        self.param_set("CTL_MODE", MODE_RAW)
        self._wheel, self._pose, self._gyro, self._att = [], [], [], []
        cmd_t, cmd_v, cmd_w = [], [], []
        robot.sync_clock()
        self._record = True
        armed = False
        try:
            t0 = clock()
            deadline = t0
            for duration, v, w in cid.plan_setpoints(plan):
                moving = round(v * 1000) != 0 or round(w * 1000) != 0
                if moving:
                    if not armed:
                        robot.arm()
                        armed = True
                    robot.command_velocity(v, w, 0.25)
                elif armed:
                    robot.stop()
                    armed = False
                cmd_t.append(clock())
                cmd_v.append(v)
                cmd_w.append(w)
                deadline += duration
                sleep(max(0.0, deadline - clock()))
        finally:
            self._record = False
            try:
                if armed:
                    robot.stop()
            finally:
                self.param_set("CTL_MODE", original)
        return self._trace(np.array(cmd_t), np.array(cmd_v), np.array(cmd_w), t0)

    def _trace(self, cmd_t, cmd_v, cmd_w, t0) -> cid.Trace:
        wheel = np.array(self._wheel).reshape(-1, 3)
        pose = np.array(self._pose).reshape(-1, 4)
        gyro = np.array(self._gyro).reshape(-1, 2)
        # Time base: seconds from the first setpoint.
        return cid.Trace(wheel[:, 0] - t0, wheel[:, 1], wheel[:, 2], pose[:, 0] - t0, pose[:, 1], pose[:, 2], pose[:, 3],
                         gyro[:, 0] - t0, gyro[:, 1], cmd_t - t0, cmd_v, cmd_w)
