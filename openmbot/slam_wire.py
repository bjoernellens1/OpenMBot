"""Host decoding of the robot's passive SLAM test release (docs/SLAM.md "Firmware test release").

The firmware (built with OPENMBOT_SLAM=1) publishes OPENMBOT_SLAM_STATE (id 42260, about 2 Hz) and OPENMBOT_SLAM_WALL (id 42261, at most
5 Hz, one wall per packet, round-robin). SLAM stays disabled until a signed COMMAND_LONG 42120 enables it. It never commands motion.

`MavlinkRobot.slam_snapshot()` is the coherent read. Always compare `map_generation` of what you hold with the newest state: a new generation
(RESET, a fresh ENABLE, an automatic reset after an estimator restart) invalidates every wall of the older ones. The SLAM pose is
informational: the fused ODOMETRY stream stays authoritative, and the map-from-odom correction is computed on the host at `pose_time_us`.
"""

from typing import NamedTuple

MSG_ID_SLAM_STATE = 42260
MSG_ID_SLAM_WALL = 42261
MAV_CMD_SLAM_CONTROL = 42120
FRAME_SLAM_MAP = 1

SLAM_ENABLE, SLAM_DISABLE, SLAM_RESET, SLAM_SWEEP_BEGIN, SLAM_SWEEP_END = 1, 2, 3, 4, 5
ACTIONS = {"enable": SLAM_ENABLE, "disable": SLAM_DISABLE, "reset": SLAM_RESET, "sweep_begin": SLAM_SWEEP_BEGIN,
           "sweep_end": SLAM_SWEEP_END}

# COMMAND_ACK.result_param2 of the SLAM command (besides 0 ok, 1 unsigned, 2 bad parameters, 11 no signing key, 14 unsupported = firmware
# without OPENMBOT_SLAM).
SLAM_NOT_ENABLED = 17
SLAM_GENERATION_MISMATCH = 19
SLAM_DUPLICATE = 20  # result ACCEPTED: the same request is already queued or applied

FLAG_ENABLED, FLAG_SWEEP_ACTIVE, FLAG_SWEEP_WANTED, FLAG_POSE_VALID, FLAG_RING_FULL, FLAG_SWEEP_AUTO_ENDED = 1, 2, 4, 8, 16, 64


class SlamWall(NamedTuple):
    index: int
    k: int          # wall normal = k * 90 degrees
    x0: float       # segment in the map frame [m]
    y0: float
    x1: float
    y1: float
    obs: int
    last_obs_us: int  # device clock of the last observation growth


class SlamWalls(NamedTuple):
    """One complete wall list (all `wall_count` packets of one cycle of one map generation)."""

    map_generation: int
    cycle: int
    time_us: int
    rows: tuple


def decode_state(message) -> dict:
    """OPENMBOT_SLAM_STATE message -> a new dict."""
    f = message.flags
    return {
        "time_us": int(message.time_us), "pose_time_us": int(message.pose_time_us),
        "x": float(message.x), "y": float(message.y), "yaw": float(message.yaw),
        "cov_x": float(message.cov_x), "cov_y": float(message.cov_y), "cov_yaw": float(message.cov_yaw),
        "wheel_scale": float(message.wheel_scale), "gyro_bias": float(message.gyro_bias),
        "cpu_us_per_s": int(message.cpu_us_per_s), "sweeps": int(message.sweeps), "closures": int(message.closures),
        "rejected": int(message.rejected), "ring_drops": int(message.ring_drops), "bracket_rejects": int(message.bracket_rejects),
        "map_generation": int(message.map_generation), "walls": int(message.walls), "wall_cycle": int(message.wall_cycle),
        "stack_free_bytes": int(message.stack_free_bytes), "frame_id": int(message.frame_id),
        "enabled": bool(f & FLAG_ENABLED), "sweep_active": bool(f & FLAG_SWEEP_ACTIVE), "sweep_wanted": bool(f & FLAG_SWEEP_WANTED),
        "pose_valid": bool(f & FLAG_POSE_VALID), "ring_full": bool(f & FLAG_RING_FULL),
        "sweep_auto_ended": bool(f & FLAG_SWEEP_AUTO_ENDED), "flags": int(f),
    }


def decode_wall(message) -> tuple:
    """OPENMBOT_SLAM_WALL message -> (map_generation, cycle, time_us, wall_count, SlamWall)."""
    wall = SlamWall(int(message.wall_index), int(message.k), float(message.x0), float(message.y0), float(message.x1),
                    float(message.y1), int(message.obs), int(message.last_obs_us))
    return int(message.map_generation), int(message.cycle), int(message.time_us), int(message.wall_count), wall


class WallAssembler:
    """Collects the round-robin wall packets into complete cycles.

    Every transmit pass is one frozen snapshot with its own `cycle` number and `time_us`; a pass is assembled only from packets that share
    (map_generation, cycle, time_us). A cycle is complete when all `wall_count` indices arrived; only then `feed` returns an immutable
    SlamWalls that replaces the previous set (a wall missing from a complete cycle is removed). A packet of an older snapshot than the
    newest seen in its generation, or of an older generation, is ignored; a newer snapshot discards a partial older one. Reset on a
    confirmed device clock restart. Not thread safe: the caller holds its lock.
    """

    def __init__(self):
        self._key = None
        self._count = 0
        self._rows = {}
        self._latest_generation = None
        self._latest_time_us = None

    def feed(self, message):
        generation, cycle, time_us, count, wall = decode_wall(message)
        if self._latest_generation is not None and _older(generation, self._latest_generation):
            return None  # a packet of a superseded map generation
        if generation != self._latest_generation:
            self._latest_generation, self._latest_time_us = generation, None
            self._key, self._rows = None, {}
        if self._latest_time_us is not None and time_us < self._latest_time_us:
            return None  # a snapshot older than the newest one seen in this generation
        self._latest_time_us = time_us
        key = (generation, cycle, time_us)
        if key != self._key:
            self._key, self._count, self._rows = key, count, {}
        if count != self._count or wall.index >= count:
            return None
        self._rows[wall.index] = wall
        if len(self._rows) == self._count:
            done = SlamWalls(generation, cycle, time_us, tuple(self._rows[i] for i in range(self._count)))
            self._key, self._rows = None, {}
            return done
        return None

    def note_state(self, state: dict):
        """Apply a state dict: a newer generation drops partial data; returns the empty SlamWalls of the current generation when
        the state reports no walls (the empty-map pass), else None."""
        generation = state["map_generation"]
        if self._latest_generation is None or _older(self._latest_generation, generation):
            self._latest_generation, self._latest_time_us = generation, None
            self._key, self._rows = None, {}
        if state["walls"] == 0 and generation == self._latest_generation:
            return SlamWalls(generation, state["wall_cycle"], state["time_us"], ())
        return None


def _older(a: int, b: int) -> bool:
    """True when 16-bit counter a is older than b (wrap-safe)."""
    return a != b and ((b - a) & 0xFFFF) < 0x8000
