"""The navigation stack: sensor map -> A* -> waypoint control, with watchdogs and a gated SLAM correction.

Inputs are timestamped fused odometry (x, y, yaw in the odometry frame, continuous) and sonar ranges. There is no ground truth
input. Output is a (linear m/s, yaw rad/s) command; zero while stopped.
"""

import math
from dataclasses import dataclass, field

import numpy as np

from ..slam_lines import SENSOR_FORWARD_M, LineSlam
from ..sparse_map import BEAM_HALF_RAD, MAX_RANGE_M, SparseMap
from .control import ControlLimits, Watchdog, WaypointController, clamp, wrap
from .correction import CorrectionGate, GateConfig, compose, inverse
from .grid import InflatedGrid
from .planner import path_blocked, plan
from .validity import OdometryNoise, SonarMapConsistency, StallDetector, UncertaintyTracker, ValidityConfig


@dataclass
class Goal:
    x: float
    y: float
    sweep: bool = False             # spin 360 degrees on arrival to feed SLAM


@dataclass
class StackConfig:
    bounds: tuple = (-1.5, 5.0, -2.0, 2.0)
    res: float = 0.04
    inflate_m: float = 0.17         # circumscribed robot radius (0.127 m) plus margin
    limits: ControlLimits = field(default_factory=ControlLimits)
    gate: GateConfig = field(default_factory=GateConfig)
    pose_bound_s: float = 0.2
    sonar_bound_s: float = 0.25
    sweep_rate: float = 0.7
    initial_sweep: bool = True
    use_slam_walls: bool = False
    max_scans_per_goal: int = 8
    replan_period_s: float = 2.0
    resume_fresh_s: float = 0.5
    mark_min_range_m: float = 0.05
    offer_period_s: float = 1.0
    slam_forward_updates: bool = True  # False: LineSlam takes no single-echo EKF updates while driving (sweeps only)
    new_viewpoint_m: float = 0.30      # after an unsuccessful reacquisition sweep, drive this far (one lookahead) before the next one
    max_relocalizations: int = 3     # consecutive in-place sweeps without an accepted correction allowed to bring the pose uncertainty back inside its bound
    validity: ValidityConfig = None   # derived from inflate_m and the controller lookahead when None


class NavStack:
    def __init__(self, goals, config=None):
        self.cfg = cfg = config or StackConfig()
        self.goals = list(goals)
        self.goal_index = 0
        self.smap = SparseMap(resolution_m=cfg.res)
        self.grid = InflatedGrid(cfg.bounds, res=cfg.res, inflate_m=cfg.inflate_m)
        self.marks = {}                                   # (iy, ix) -> (x, y) first-contact sonar evidence
        self.controller = WaypointController(cfg.limits)
        self.watchdog = Watchdog(cfg.pose_bound_s, cfg.sonar_bound_s)
        self.gate = CorrectionGate(cfg.gate)
        vcfg = cfg.validity or ValidityConfig(inflate_m=cfg.inflate_m, lookahead_m=cfg.limits.lookahead)
        self.noise = OdometryNoise()
        self.tracker = UncertaintyTracker(self.noise, vcfg)      # dead-reckoning covariance since the last accepted correction
        self.consistency = SonarMapConsistency(vcfg)
        self.stall = StallDetector(self.noise, vcfg)
        self.inconsistent = None                          # reason, set by the sonar-vs-map check
        self.stalled = None
        self.slam = LineSlam(project_first_sweep=True, forward_updates=cfg.slam_forward_updates)
        self.odom = None                                  # (t, x, y, yaw) continuous fused odometry
        self.att = None                                   # (roll, pitch, z, jolt) from the fused 6D pose
        self.sonar = None                                 # (t, range or None)
        self.last_hit = None
        self.path = None                                  # map-frame waypoints
        self.path_version = -1
        self.state = "init"
        self.stop_reason = None                           # latched terminal reason ('localization ambiguous', 'no route', ...)
        self.stopped_for = None                           # transient (stale data) reason
        self.fresh_since = None
        self.cmd = (0.0, 0.0)
        self.events = []                                  # dicts: t, kind, ...
        self.replans = 0
        self.stops = {}                                   # reason -> count
        self.scans_left = cfg.max_scans_per_goal
        self.scan_plan = []
        self.sweep_target = None
        self.sweeps_done = 0
        self.relocalizations = 0
        self.last_source = None
        self.reacq_pose = None                            # where the running reacquisition sweep started
        self.failed_reacq_pose = None                     # where the last reacquisition sweep brought no accepted correction
        self.sweep_yaw0 = None
        self.summary_seen = 0
        self.slam_odom = None
        self.slam_events_seen = 0
        self.slam_rejected_seen = 0
        self.last_offer_t = -1e9
        self.last_plan_t = -1e9
        self.moving_forward = False
        self.done = False
        self.ticks = 0

    # -- sensor inputs ---------------------------------------------------------------------------------
    def on_odometry(self, t, x, y, yaw, att=None, motion=None, noise=None):
        """`motion` = (wheel forward speed m/s, gravity-compensated forward acceleration m/s^2) for the stall check; `noise` =
        the estimator's OdometryNoise (including its current gyro-bias variance)."""
        ds = 0.0
        if self.odom is not None:
            ds = (x - self.odom[1]) * math.cos(self.odom[3]) + (y - self.odom[2]) * math.sin(self.odom[3])
        if noise is not None:
            self.noise = noise
            self.tracker.set_noise(noise)
            self.stall.noise = noise
        self.tracker.propagate(t, ds, yaw)
        if self.odom is not None and self.stalled is None:
            self.stalled = self.stall.update(t, self.cmd[0], ds, *(motion or (None, None)))
        self.odom = (t, x, y, yaw)
        self.att = att

    def pose_map(self):
        t, x, y, yaw = self.odom
        return self.gate.apply((x, y, yaw))

    def on_sonar(self, t, rng):
        self.sonar = (t, rng)
        if self.odom is None:
            return
        _, ox, oy, oyaw = self.odom
        px, py, pyaw = self.pose_map()
        sx, sy = px + SENSOR_FORWARD_M * math.cos(pyaw), py + SENSOR_FORWARD_M * math.sin(pyaw)
        self.smap.add_sample(t, sx, sy, pyaw, rng, pivot=(px, py))
        if self.state in ("navigate", "scan") and self.inconsistent is None:
            self.inconsistent = self.consistency.update(sx, sy, pyaw, rng, self.tracker.pos_sigma, self.tracker.yaw_sigma)
        self._update_marks(sx, sy, pyaw, rng)
        self.last_hit = (t, rng)
        self.slam_odom = (ox, oy, oyaw)
        self.slam.add_sample(t, (ox, oy, oyaw), rng, self.att)

    def _update_marks(self, sx, sy, yaw, rng):
        grid = self.grid
        reach = (rng if rng is not None else MAX_RANGE_M) - 0.10
        clear = [k for k, (mx, my) in self.marks.items()
                 if 0.03 < math.hypot(mx - sx, my - sy) < reach
                 and abs(wrap(math.atan2(my - sy, mx - sx) - yaw)) <= BEAM_HALF_RAD - math.radians(2.0)]
        for k in clear:
            del self.marks[k]
        if rng is None or rng < self.cfg.mark_min_range_m or rng > 1.5:
            return
        # the nearest surface in the cone sits at `rng` on an unknown bearing: mark the arc
        for off in (-BEAM_HALF_RAD * 0.5, 0.0, BEAM_HALF_RAD * 0.5):
            mx, my = sx + rng * math.cos(yaw + off), sy + rng * math.sin(yaw + off)
            iy, ix = grid.cell(mx, my)
            if grid.inside(iy, ix):
                self.marks[(iy, ix)] = (mx, my)

    def _refresh_grid(self):
        grid = self.grid
        grid.update_from_map(self.smap)
        if self.cfg.use_slam_walls and self.gate.reference is not None:
            inv = inverse(self.gate.reference)
            segs = []
            for x0, y0, x1, y1, *_ in self.slam.segments(min_obs=2):
                a = compose(inv, (x0, y0, 0.0))
                b = compose(inv, (x1, y1, 0.0))
                segs.append((a[0], a[1], b[0], b[1]))
            grid.set_segments(segs)
        if self.marks:
            for (iy, ix) in self.marks:
                grid.core[iy, ix] = True
            grid._inflate()

    def _refresh_walls(self):
        """SLAM walls in the corrected frame for the sonar-vs-map check."""
        if self.gate.reference is None:
            return
        inv = inverse(self.gate.reference)
        segs = []
        for x0, y0, x1, y1, *_ in self.slam.segments(min_obs=1):
            a, b = compose(inv, (x0, y0, 0.0)), compose(inv, (x1, y1, 0.0))
            segs.append((a[0], a[1], b[0], b[1]))
        self.consistency.set_walls(segs)

    def _wall_records(self):
        slam = self.slam
        return [[int(slam.k[i]), round(float(slam.x[5 + i]), 4), int(slam.obs[i]), round(float(slam.ext[i, 0]), 3),
                 round(float(slam.ext[i, 1]), 3)] for i in range(slam.n)]       # [k, offset c, observations, extent lo, hi]

    # -- logging helpers ---------------------------------------------------------------------------------
    def _event(self, t, kind, **info):
        self.events.append({"t": round(t, 4), "kind": kind, **info})

    def _count_stop(self, t, reason, expiry=None):
        self.stops[reason] = self.stops.get(reason, 0) + 1
        self.watchdog.record(reason, expiry, t)
        self._event(t, "stop", reason=reason, expiry_t=expiry, latency=None if expiry is None else round(t - expiry, 4))

    # -- SLAM correction -----------------------------------------------------------------------------------
    def _offer_correction(self, t, force=False):
        slam = self.slam
        if not slam.frame_set or slam.n == 0 or self.slam_odom is None:
            return
        if not force and t - self.last_offer_t < self.cfg.offer_period_s:
            return
        self.last_offer_t = t
        # Only a completed sweep may export a correction. Forward single-echo EKF updates are SLAM-internal: 14 of them with small
        # chi2 each accumulated +0.215 m of map<-odom shift while odometry alone was 0.034 m off. After the reference, a sweep may
        # shift the frame only if its accepted associations (LineSlam.sweep_summary, recorded before any merge) re-observed walls
        # that were mapped before it on BOTH normal axes, with no refused/ambiguous association and no merge touching them: one
        # re-observed wall (or several parallel ones) leaves the tangential axis unconstrained. Anything else HOLDS the correction
        # (no partial per-axis shift: the gate's innovation test is on the full SE(2) offset).
        source = "forward-suppressed"
        if force:
            summary = slam.sweep_summary
            fresh = summary["sweep"] > self.summary_seen
            self.summary_seen = max(self.summary_seen, summary["sweep"])
            if not fresh:
                source = "sweep-unprocessed"            # this end_sweep produced no new association summary (skipped sweep)
            elif self.gate.reference is None:
                source = "sweep"
            else:
                old = [a for a in summary["associations"] if not a["new"] and a["id"] < summary["first_new_id"]]
                ids = {a["id"] for a in old}
                merged = any(m["removed"] in ids or m["survivor"] in ids for m in summary["merges"])
                if summary["rejected"]:
                    source = "revisit-ambiguous"
                elif merged:
                    source = "revisit-merged"
                elif {a["axis"] for a in old} != {0, 1}:
                    source = "revisit-one-axis" if old else "sweep-no-revisit"
                else:
                    source = "revisit"
        self.last_source = source
        if source not in ("sweep", "revisit"):
            pos_std, yaw_std = slam.spread()
            self._event(t, "correction", verdict="suppressed", reason=source, source=source,
                        slam_std=[round(pos_std, 4), round(math.degrees(yaw_std), 3)], correction=[round(v, 4) for v in self.gate.correction],
                        slam_pose=[round(v, 4) for v in slam.pose()], odom=[round(v, 4) for v in self.slam_odom], walls=self._wall_records())
            return
        ambiguity = None
        events = slam.events[self.slam_events_seen:]
        self.slam_events_seen = len(slam.events)
        for e in events:
            if e["shift_m"] > 0.20 or abs(e["dyaw_deg"]) > 6.0:
                ambiguity = f"revisit closure jumped {e['shift_m']:.2f} m / {e['dyaw_deg']:.1f} deg"
        rejected = slam.rejected - self.slam_rejected_seen
        self.slam_rejected_seen = slam.rejected
        if ambiguity is None and rejected >= 2:
            ambiguity = f"{rejected} wall associations rejected (competing hypothesis)"
        pos_std, yaw_std = slam.spread()
        decision = self.gate.offer(t, slam.pose(), self.slam_odom, pos_std, yaw_std, generation=slam.merged, ambiguity=ambiguity)
        self._event(t, "correction", verdict=decision.verdict, reason=decision.reason, source=source,
                    slam_std=[round(pos_std, 4), round(math.degrees(yaw_std), 3)],
                    innovation=None if decision.innovation is None else [round(v, 4) for v in decision.innovation],
                    chi2=None if decision.chi2 is None else round(decision.chi2, 2),
                    correction=[round(v, 4) for v in self.gate.correction],
                    slam_pose=[round(v, 4) for v in slam.pose()], odom=[round(v, 4) for v in self.slam_odom],
                    walls=self._wall_records())
        if decision.verdict in ("reference", "accept"):
            self.tracker.reset()
            self.relocalizations = 0
            self.failed_reacq_pose = None                  # the limit counts consecutive attempts that brought no accepted correction
        self._refresh_walls()
        if decision.verdict == "ambiguous" and self.stop_reason is None:
            self.stop_reason = "localization ambiguous"
            self._count_stop(t, self.stop_reason)

    # -- main step -------------------------------------------------------------------------------------------
    def step(self, now):
        """One control tick; returns (linear, yaw_rate). Safe-by-default: every non-fresh path returns (0, 0)."""
        self.ticks += 1
        last_pose = None if self.odom is None else self.odom[0]
        last_sonar = None if self.sonar is None else self.sonar[0]
        stale = self.watchdog.check(now, last_pose, last_sonar, self.moving_forward)
        if stale is not None:
            return self._stop_for_stale(now, *stale)
        if self.stopped_for is not None:
            if not self.watchdog.fresh(now, last_pose, last_sonar):
                self.fresh_since = None
                return self._zero()
            self.fresh_since = self.fresh_since if self.fresh_since is not None else now
            if now - self.fresh_since < self.cfg.resume_fresh_s:
                return self._zero()
            self._event(now, "resume", after=self.stopped_for)
            self.stopped_for = None
        if self.stop_reason is not None or self.done:
            return self._zero()
        self._offer_correction_if_due(now)
        self._check_validity(now)
        if self.stop_reason is not None:
            return self._zero()
        v, w = self._behave(now)
        if v > 0.0:
            # A stop or turn can transition to forward motion on this very tick.
            stale = self.watchdog.check(now, last_pose, last_sonar, moving_forward=True)
            if stale is not None:
                return self._stop_for_stale(now, *stale)
        self.moving_forward = v > 0.0
        self.cmd = (v, w)
        return v, w

    def _check_validity(self, now):
        """Latch the first failed check. Uncertainty only matters once the robot translates (an in-place sweep is how it is reduced)."""
        reason = detail = None
        if self.stalled is not None:
            reason, detail = "stalled", self.stalled
        elif self.inconsistent is not None:
            reason, detail = "localization inconsistent", self.inconsistent
        elif self.gate.ambiguous:
            reason, detail = "localization ambiguous", "competing or persistently rejected corrections"
        elif self.state == "navigate" and (why := self.tracker.check()) is not None:
            # The bound stops translation. Reacquire in place if attempts remain and the inflated footprint is clear; the robot
            # continues only once a new processed sweep brought the uncertainty back inside the bound (checked again next tick).
            if self.reacquire_allowed():
                self._reacquire(now, self.odom[3], "bound")
            else:
                reason, detail = "localization uncertain", why + self._reacquire_note()
        if reason is not None and self.stop_reason is None:
            self.stop_reason = reason
            self._event(now, "validity", reason=reason, detail=detail, pos_sigma=round(self.tracker.pos_sigma, 4),
                        yaw_sigma_deg=round(math.degrees(self.tracker.yaw_sigma), 3))
            self._count_stop(now, reason)

    def reacquire_allowed(self):
        """Attempts left (they share the relocalization limit) and the robot's inflated cell, which contains the in-place turning
        footprint (0.17 m inflation > 0.127 m circumscribed radius), is free."""
        if self.relocalizations >= self.cfg.max_relocalizations:
            return False
        px, py, _ = self.pose_map()
        if self.failed_reacq_pose is not None and math.hypot(px - self.failed_reacq_pose[0], py - self.failed_reacq_pose[1]) < self.cfg.new_viewpoint_m:
            return False                                  # a second sweep from the same viewpoint sees the same walls: move first
        return not self.grid.blocked_at(px, py)

    def _reacquire_note(self):
        if self.relocalizations >= self.cfg.max_relocalizations:
            return f"; {self.relocalizations} reacquisition sweeps used"
        if self.failed_reacq_pose is not None:
            px, py, _ = self.pose_map()
            if math.hypot(px - self.failed_reacq_pose[0], py - self.failed_reacq_pose[1]) < self.cfg.new_viewpoint_m:
                return "; no new viewpoint since the last unsuccessful reacquisition sweep"
        return "; footprint not clear for an in-place sweep"

    def _reacquire(self, now, yaw, why):
        self.relocalizations += 1
        self.reacq_pose = self.pose_map()[:2]
        self._event(now, "relocalize", why=why, attempt=self.relocalizations, pos_sigma=round(self.tracker.pos_sigma, 4),
                    yaw_sigma_deg=round(math.degrees(self.tracker.yaw_sigma), 3))
        self.controller.reset()
        self.state = "sweep"
        self._begin_sweep(yaw)

    def _stop_for_stale(self, now, reason, expiry):
        if self.stopped_for != reason:
            self.stopped_for = reason
            self._count_stop(now, reason, expiry)
        self.fresh_since = None
        return self._zero()

    def _zero(self):
        self.controller.v = self.controller.w = 0.0
        self.moving_forward = False
        self.cmd = (0.0, 0.0)
        return 0.0, 0.0

    def _offer_correction_if_due(self, now):
        if self.state != "sweep":
            self._offer_correction(now)

    def _behave(self, now):
        t, x, y, yaw = self.odom
        if self.state == "init":
            self.state = "sweep" if self.cfg.initial_sweep else "navigate"
            if self.state == "sweep":
                self._begin_sweep(yaw)
        if self.state == "sweep":
            return self._sweep(now, yaw)
        if self.state == "scan":
            return self._scan(now, yaw)
        return self._navigate(now)

    # -- sweeps (SLAM input) -----------------------------------------------------------------------------------
    def _begin_sweep(self, yaw):
        self.sweep_yaw0, self.sweep_acc, self.sweep_last = yaw, 0.0, yaw
        self.slam.begin_sweep()

    def _sweep(self, now, yaw):
        self.sweep_acc += wrap(yaw - self.sweep_last)
        self.sweep_last = yaw
        if self.sweep_acc >= math.tau - 0.05:
            self.slam.end_sweep()
            self._offer_correction(now, force=True)
            if self.reacq_pose is not None:
                # Only a viewpoint-diversity failure (new walls only, or one normal axis re-observed) is repeated by sweeping again from
                # the same place; a held or merged outcome changed the SLAM state, so another sweep there is a different experiment.
                if self.relocalizations > 0 and self.last_source in ("revisit-one-axis", "sweep-no-revisit"):
                    self.failed_reacq_pose = self.reacq_pose
                self.reacq_pose = None
            self._event(now, "sweep_end", walls=self.slam.n)
            self.sweeps_done += 1
            if self.slam.n == 0 and self.sweeps_done < 2:
                # The first sweep only fixes the Manhattan frame; the second one runs with the heading prior.
                self._begin_sweep(yaw)
                return 0.0, 0.0
            self.sweeps_done = 0
            self.state = "navigate"
            return 0.0, 0.0
        rate = self.cfg.sweep_rate
        self.controller.v, self.controller.w = 0.0, rate
        return 0.0, rate

    def _scan(self, now, yaw):
        """Short in-place look left and right so the sonar reveals an obstacle's extent."""
        if not self.scan_plan:
            self.state = "navigate"
            self.path = None
            return 0.0, 0.0
        target = self.scan_plan[0]
        err = wrap(target - yaw)
        if abs(err) < math.radians(4.0):
            self.scan_plan.pop(0)
            return 0.0, 0.0
        w = clamp(2.0 * err, -0.7, 0.7)
        if abs(w) < 0.25:
            w = math.copysign(0.25, w)
        self.controller.v, self.controller.w = 0.0, w
        return 0.0, w

    # -- navigation --------------------------------------------------------------------------------------------
    def _navigate(self, now):
        cfg = self.cfg
        if self.goal_index >= len(self.goals):
            self.done = True
            self._event(now, "done")
            return 0.0, 0.0
        goal = self.goals[self.goal_index]
        t, ox, oy, oyaw = self.odom
        # Corrections are decided once per offer period: if the next period of driving would break the uncertainty bound, spin
        # in place first (the sweep re-observes the walls). The bound itself stops the robot in _check_validity.
        if (self.reacquire_allowed() and self.tracker.check() is None
                and self.tracker.would_exceed(cfg.offer_period_s, cfg.limits.v_max, oyaw)):
            self._reacquire(now, oyaw, "predicted")
            return 0.0, 0.0
        px, py, pyaw = self.pose_map()
        # first-contact obstacle check inside the stopping distance
        if self.sonar is not None and self.sonar[1] is not None and now - self.sonar[0] <= 0.13:
            v = self.controller.v
            if v > 0.02 and self.sonar[1] < self.controller.stop_distance(v):
                self._count_stop(now, "obstacle within stopping distance")
                self._event(now, "obstacle", range=self.sonar[1], speed=v, sample_t=self.sonar[0])
                self.controller.v = 0.0
                self.path = None
                if self.scans_left > 0:
                    self.scans_left -= 1
                    self.scan_plan = [wrap(oyaw + math.radians(40)), wrap(oyaw - math.radians(40)), oyaw]
                    self.state = "scan"
                self.last_plan_t = -1e9
                return 0.0, 0.0
        # replan?
        need = self.path is None
        reason = "initial" if self.path is None and self.replans == 0 and not self.events_has("plan") else "no path"
        if not need and now - self.last_plan_t >= 0.25:
            self._refresh_grid()
            if self.grid.version != self.path_version and path_blocked(self.grid, [(px, py)] + self.path[1:]):
                need, reason = True, "path blocked by new occupancy"
            self.path_version = self.grid.version
        if need:
            self._refresh_grid()
            points = plan(self.grid, (px, py), (goal.x, goal.y))
            self.last_plan_t = now
            if points is None:
                self.stop_reason = "no route"
                self._count_stop(now, self.stop_reason)
                return 0.0, 0.0
            first = not self.events_has("plan")
            if not first:
                self.replans += 1
            self._event(now, "plan", reason=("initial" if first else reason), length=round(_length(points), 3), n=len(points))
            self.path = points
            self.path_version = self.grid.version
            self.controller.index = 0
        if self.path is None:
            return 0.0, 0.0
        # follow the path in the continuous odometry frame
        odom_path = [self.gate.to_odom(p) for p in self.path]
        rng = None
        if self.sonar is not None and self.sonar[1] is not None and now - self.sonar[0] <= 0.13:
            rng = self.sonar[1]
        v, w, arrived = self.controller.command(now, (ox, oy, oyaw), odom_path, rng)
        if arrived:
            self._event(now, "goal_reached", index=self.goal_index)
            self.goal_index += 1
            self.path = None
            self.scans_left = cfg.max_scans_per_goal
            self.controller.reset()
            if goal.sweep:
                self.state = "sweep"
                self._begin_sweep(oyaw)
            return 0.0, 0.0
        return v, w

    def events_has(self, kind):
        return any(e["kind"] == kind for e in self.events)


def _length(points):
    return sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(points, points[1:]))
