"""Passive SLAM on the dashboard host, fed by the real robot's device timestamps."""

import logging
import math
import threading
import time
from collections import deque

from .slam import GridSlam, Noise

_LOG = logging.getLogger(__name__)


def real_filter(calibration, sonar_offset, **overrides):
    profile = {
        "particles": 8,
        "bounds": (-5.0, -5.0, 5.0, 5.0),
        "res": 0.06,
        "noise": Noise(trans_per_rad=0.005, rot_per_rad=0.02, yaw_walk=0.002, bias_prior=0.00035),
        "temperature": 0.15,
        "min_beams": 6,
        "beam_deg": 4.0,
        "turn_scan_deg": 65.0,
        "travel_scan_m": 0.50,
        "match_yaw_deg": 4.0,
        "match_margin": 0.10,
        "keep_neff": 0.5,
        "range_noise_m": 0.08,
        "sonar_offset": sonar_offset,
        "beam_half_rad": calibration.sonar_beam_width_rad / 2,
        "max_range_m": calibration.sonar_max_range_m,
    }
    return GridSlam(**(profile | overrides))


class SlamSession:
    """Keep the filter in a local frame and report its pose in the odometry frame."""

    def __init__(self, estimator):
        self.estimator = estimator
        self.origin = None

    def local_pose(self, pose):
        x, y, yaw = pose
        ox, oy, oyaw = self.origin or pose
        c, s = math.cos(oyaw), math.sin(oyaw)
        dx, dy = x - ox, y - oy
        return c * dx + s * dy, -s * dx + c * dy, math.remainder(yaw - oyaw, math.tau)

    def add_sample(self, stamp_us, pose, echo, sonar_offset=None):
        if self.origin is None:
            self.origin = pose
        self.estimator.add_sample(stamp_us / 1e6, self.local_pose(pose), echo, sonar_offset)

    def pose(self):
        ox, oy, oyaw = self.origin
        lx, ly, lyaw = self.estimator.pose()
        c, s = math.cos(oyaw), math.sin(oyaw)
        return ox + c * lx - s * ly, oy + s * lx + c * ly, math.remainder(oyaw + lyaw, math.tau)


class LiveSlam:
    """Bounded worker queue. The robot control and telemetry threads never run the filter."""

    def __init__(self, factory, debug=None):
        self._factory, self._debug = factory, debug
        self._cv = threading.Condition()
        self._queue = deque(maxlen=32)
        self._epoch = 0
        self._last_stamp = -1
        self._dropped = 0
        self._latest = None
        self._running = True
        self._worker = threading.Thread(target=self._run, name="sonar-slam", daemon=True)
        self._worker.start()

    def submit(self, stamp_us, pose, echo, sonar_offset=None):
        with self._cv:
            if stamp_us <= self._last_stamp or not self._running:
                return
            self._last_stamp = stamp_us
            if len(self._queue) == self._queue.maxlen:
                self._dropped += 1
            self._queue.append((stamp_us, pose, echo, sonar_offset, time.monotonic()))
            self._cv.notify()

    def reset(self):
        with self._cv:
            self._epoch += 1
            self._queue.clear()
            self._last_stamp = -1
            self._dropped = 0
            self._latest = None

    def snapshot(self, odom=None, pose_t_us=None):
        with self._cv:
            latest = self._latest
            stats = {"mode": "shadow", "scans": 0, "samples": 0, "dropped": self._dropped}
        if latest is not None:
            data, received, last_odom = latest
            stats.update(data, age_ms=round((time.monotonic() - received) * 1000, 1))
            if "pose" in stats and odom is not None and pose_t_us is not None and pose_t_us >= stats["stamp_us"]:
                # Apply the last correction to current odometry during a gap in echoes.
                pose = stats["pose"]
                dx, dy = odom[0] - last_odom[0], odom[1] - last_odom[1]
                yaw_correction = pose["yaw"] - last_odom[2]
                c, s = math.cos(yaw_correction), math.sin(yaw_correction)
                x, y = pose["x"] + c * dx - s * dy, pose["y"] + s * dx + c * dy
                stats.update(pose={"x": x, "y": y, "yaw": math.remainder(odom[2] + yaw_correction, math.tau)},
                             pose_t_us=pose_t_us, offset_m=round(math.hypot(x - odom[0], y - odom[1]), 3))
        return stats

    def close(self):
        with self._cv:
            self._running = False
            self._cv.notify()
        self._worker.join(timeout=1.0)

    def _run(self):
        epoch, session, failed = -1, None, False
        while True:
            with self._cv:
                self._cv.wait_for(lambda: self._queue or not self._running)
                if not self._running:
                    return
                stamp, odom, echo, sonar_offset, received = self._queue.popleft()
                if epoch != self._epoch:
                    epoch, session, failed = self._epoch, None, False
            try:
                if session is None:
                    session = SlamSession(self._factory())
                    samples = 0
                    scan_ms = 0.0
                estimator = session.estimator
                scans = estimator.scans
                start = time.monotonic()
                session.add_sample(stamp, odom, echo, sonar_offset)
                compute_ms = 1000 * (time.monotonic() - start)
                if estimator.scans != scans:
                    scan_ms = compute_ms
                samples += 1
                x, y, yaw = session.pose()
                sigma_m, sigma_yaw = estimator.spread()
                stats = {
                    "stamp_us": stamp, "pose_t_us": stamp, "samples": samples, "scans": estimator.scans,
                    "matched_particles": estimator.matched, "scan_ms": round(scan_ms, 1),
                    "pose": {"x": x, "y": y, "yaw": yaw},
                    "offset_m": round(math.hypot(x - odom[0], y - odom[1]), 3),
                    "offset_deg": round(math.degrees(math.remainder(yaw - odom[2], math.tau)), 2),
                    "sigma_m": round(sigma_m, 3), "sigma_deg": round(math.degrees(sigma_yaw), 2),
                }
                if self._debug is not None:
                    self._debug("slam_input", epoch=epoch, stamp_us=stamp, odom=odom, range_m=echo,
                                sonar_offset=sonar_offset, scan_ms=stats["scan_ms"], scans=estimator.scans)
                failed = False
            except Exception:
                # The odometry and mapper remain live even if the experimental filter fails.
                if not failed:
                    _LOG.exception("SLAM processing failed")
                failed = True
                stats = {"error": "SLAM processing failed", "scans": 0, "samples": 0}
                session = None
            with self._cv:
                if epoch == self._epoch:
                    self._latest = stats, received, odom
