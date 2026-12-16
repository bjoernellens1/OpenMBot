"""Gated global map<-odom correction from SLAM.

SLAM never drives the robot's continuous pose. It offers candidate corrections C_k = slam_pose (+) odom_pose^-1; this gate accepts
one only if it is consistent with the current correction, otherwise holds the last credible value. Persistent disagreement
or a flagged ambiguity beyond a bound latches 'localization ambiguous' and the stack stops.
"""

import math
from dataclasses import dataclass


def wrap(a):
    return math.remainder(a, math.tau)


def compose(a, b):
    """a (+) b for SE(2) triples (x, y, yaw)."""
    c, s = math.cos(a[2]), math.sin(a[2])
    return (a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], wrap(a[2] + b[2]))


def inverse(a):
    c, s = math.cos(a[2]), math.sin(a[2])
    return (-(c * a[0] + s * a[1]), s * a[0] - c * a[1], wrap(-a[2]))


@dataclass
class GateConfig:
    max_pos_std_m: float = 0.10
    max_yaw_std_deg: float = 4.0
    chi2_limit: float = 11.34          # 99 % for 3 dof
    max_jump_m: float = 0.25           # a single accepted step above this is a 'large jump'
    max_jump_deg: float = 8.0
    drift_pos_rate: float = 0.02       # m / sqrt(s) allowed correction drift
    drift_yaw_rate_deg: float = 0.5    # deg / sqrt(s)
    settle_offers: int = 2             # consistent offers needed after a map_generation change
    ambiguous_hold_s: float = 8.0      # continuous holding on disagreement before 'localization ambiguous'
    ambiguous_rejects: int = 4         # ... or this many rejected offers in a row
    max_unverified_travel_m: float = 2.0   # dead reckoning allowed since the last credible (accepted) correction ...
    max_unverified_s: float = 25.0         # ... and the time (a gyro bias drifts heading even while stationary)
    competing_pos_m: float = 0.08      # rejected offers within this of each other form a competing hypothesis
    competing_deg: float = 2.5


@dataclass
class Decision:
    verdict: str            # 'reference' | 'accept' | 'hold' | 'ambiguous'
    reason: str
    innovation: tuple | None = None
    chi2: float | None = None


class CorrectionGate:
    def __init__(self, config=None):
        self.cfg = config or GateConfig()
        self.reference = None            # C_0, the first credible SLAM-vs-odom offset (defines the start frame)
        self.correction = (0.0, 0.0, 0.0)  # accepted delta C, map = correction (+) odom
        self.cov = (0.0, 0.0)            # (pos var, yaw var) of the accepted correction
        self.accept_t = None
        self.generation = None
        self.settle = 0
        self.reject_streak = []          # recent rejected candidates (delta C)
        self.reject_since = None
        self.ambiguous = False
        self.travel = 0.0                # odometry path length since the last accepted correction
        self.verified_t = None           # time of the last accepted correction (or of the first odometry sample)
        self.history = []                # (t, Decision) for logs

    def note_travel(self, ds):
        """Add odometry path length. Beyond the unverified budget the pose can no longer be trusted: latch ambiguity."""
        self.travel += abs(ds)
        if self.travel > self.cfg.max_unverified_travel_m:
            self.ambiguous = True
        return self.ambiguous

    def note_time(self, t):
        if self.verified_t is None:
            self.verified_t = t
        elif t - self.verified_t > self.cfg.max_unverified_s:
            self.ambiguous = True
        return self.ambiguous

    def _log(self, t, decision):
        self.history.append((t, decision))
        return decision

    def offer(self, t, slam_pose, odom_pose, pos_std, yaw_std, generation=0, ambiguity=None):
        """Offer a candidate. `ambiguity` is a text reason when the SLAM source itself flags a competing association,
        a large unverified revisit jump or similar; it forces a hold and counts toward the ambiguity bound."""
        cfg = self.cfg
        raw = compose(slam_pose, inverse(odom_pose))               # C_k
        if self.reference is None:
            if pos_std > cfg.max_pos_std_m or math.degrees(yaw_std) > cfg.max_yaw_std_deg or ambiguity:
                return self._log(t, Decision("hold", "reference not credible"))
            self.reference, self.generation = raw, generation
            self.correction, self.cov, self.accept_t = (0.0, 0.0, 0.0), (pos_std ** 2, yaw_std ** 2), t
            self.travel, self.ambiguous, self.verified_t = 0.0, False, t
            return self._log(t, Decision("reference", "first credible offset defines the start frame"))
        cand = compose(inverse(self.reference), raw)               # delta C relative to the start frame
        d = compose(inverse(self.correction), cand)                # innovation vs the current correction
        dpos, dyaw = math.hypot(d[0], d[1]), d[2]
        dt = max(t - self.accept_t, 0.0)
        var_p = pos_std ** 2 + self.cov[0] + (cfg.drift_pos_rate ** 2) * dt + 1e-4
        var_y = yaw_std ** 2 + self.cov[1] + (math.radians(cfg.drift_yaw_rate_deg) ** 2) * dt + math.radians(0.5) ** 2
        chi2 = (d[0] ** 2 + d[1] ** 2) / var_p + dyaw ** 2 / var_y
        info = (d[0], d[1], dyaw)

        if generation != self.generation:
            self.generation, self.settle = generation, cfg.settle_offers
        if pos_std > cfg.max_pos_std_m or math.degrees(yaw_std) > cfg.max_yaw_std_deg:
            return self._hold(t, "covariance", info, chi2, cand, count=False)
        if self.settle > 0:
            self.settle -= 1
            return self._hold(t, "map_generation settling", info, chi2, cand, count=False)
        if ambiguity:
            return self._hold(t, f"ambiguity: {ambiguity}", info, chi2, cand, count=True)
        if (chi2 > cfg.chi2_limit or dpos > cfg.max_jump_m or abs(math.degrees(dyaw)) > cfg.max_jump_deg):
            return self._hold(t, "innovation gate", info, chi2, cand, count=True)
        self.correction, self.cov, self.accept_t = cand, (pos_std ** 2, yaw_std ** 2), t
        self.reject_streak, self.reject_since, self.ambiguous = [], None, False
        self.travel, self.verified_t = 0.0, t
        return self._log(t, Decision("accept", "consistent", info, chi2))

    def _hold(self, t, reason, info, chi2, cand, count):
        cfg = self.cfg
        if count:
            if self.reject_since is None:
                self.reject_since = t
            self.reject_streak.append(cand)
            competing = (len(self.reject_streak) >= 2 and all(
                math.hypot(c[0] - cand[0], c[1] - cand[1]) <= cfg.competing_pos_m
                and abs(math.degrees(wrap(c[2] - cand[2]))) <= cfg.competing_deg for c in self.reject_streak[-3:]))
            if (t - self.reject_since >= cfg.ambiguous_hold_s or len(self.reject_streak) >= cfg.ambiguous_rejects
                    or (competing and len(self.reject_streak) >= 3)):
                self.ambiguous = True
                return self._log(t, Decision("ambiguous", "localization ambiguous: " + reason, info, chi2))
        return self._log(t, Decision("hold", reason, info, chi2))

    def apply(self, odom_pose):
        """Corrected (map-frame) pose of an odometry pose under the current accepted correction."""
        return compose(self.correction, odom_pose)

    def to_odom(self, map_xy):
        """Map-frame point expressed in the odometry frame (for the controller)."""
        inv = inverse(self.correction)
        return compose(inv, (map_xy[0], map_xy[1], 0.0))[:2]
