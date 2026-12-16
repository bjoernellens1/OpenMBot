"""Bounded odometry-frame observations from the four downward-looking spots."""

import math
import threading
from collections import deque
from uuid import uuid4

from .model.mbot2_spec import QUAD_SPOT_Y, QUAD_X


class FloorPatterns:
    def __init__(self, capacity=512):
        self._rows = deque(maxlen=capacity)
        self._lock = threading.Lock()
        self.revision = 0
        self._epoch = uuid4().hex

    def clear(self):
        with self._lock:
            self._rows.clear()
            self.revision += 1
            self._epoch = uuid4().hex

    def add(self, time_us, pose, rgb, codes=None, light=None):
        x, y, yaw = pose[:3]
        c, s = math.cos(yaw), math.sin(yaw)
        spots = tuple((round(x + c * QUAD_X - s * side, 4), round(y + s * QUAD_X + c * side, 4))
                      for side in QUAD_SPOT_Y)
        rgb = tuple(tuple(pixel) for pixel in rgb) if rgb is not None else None
        codes = tuple(codes) if codes is not None else None
        with self._lock:
            if self._rows:
                previous = self._rows[-1]
                if time_us <= previous["t_us"]:
                    return
                if previous["rgb"] == rgb and previous["codes"] == codes and previous["light"] == light:
                    displacement = max(math.hypot(u - px, v - py)
                                       for (u, v), (px, py) in zip(spots, previous["xy"]))
                    if displacement < 0.012:
                        return
            self.revision += 1
            self._rows.append({"id": self.revision, "t_us": time_us, "xy": spots, "rgb": rgb,
                               "codes": codes, "light": light})

    def snapshot(self, after=0, epoch=None):
        with self._lock:
            if epoch != self._epoch:
                after = 0
            return {"epoch": self._epoch, "rev": self.revision, "capacity": self._rows.maxlen,
                    "samples": [row for row in self._rows if row["id"] > after]}
