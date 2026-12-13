"""Evaluate sonar and Quad RGB corrections against a separate simulated survey."""

import argparse
from collections import Counter
from dataclasses import dataclass
import hashlib
import json
import math
from pathlib import Path
import random
from statistics import median
from time import perf_counter_ns

from openmbot.mapping import Pose
from scripts.odometry_baselines import load_inputs


@dataclass(frozen=True)
class Surface:
    axis: int
    position_m: float
    span: tuple[float, float]


@dataclass(frozen=True)
class Marker:
    surface: Surface
    code: tuple[int, int, int, int]


@dataclass(frozen=True)
class Echo:
    range_m: float | None
    quality: float


_WALLS = (
    Surface(0, -1.42, (-1.38, 1.65)), Surface(0, 1.72, (-1.38, 1.65)),
    Surface(1, -1.38, (-1.42, 1.72)), Surface(1, 1.65, (-1.42, 1.72)),
)
_MARKERS = (
    Marker(Surface(0, 0.24, (-0.55, 0.96)), (0, 1, 1, 0)),
    Marker(Surface(0, 0.56, (-0.55, 0.96)), (0, 1, 0, 1)),
    Marker(Surface(1, 0.31, (-0.55, 0.96)), (0, 0, 1, 1)),
    Marker(Surface(1, 0.60, (-0.55, 0.96)), (0, 1, 1, 1)),
    Marker(Surface(0, -0.18, (-0.45, 0.50)), (1, 0, 0, 1)),
    Marker(Surface(0, -0.24, (-0.45, 0.50)), (1, 0, 0, 1)),
)
_BEAM_RAD = tuple(map(math.radians, (-15, -7.5, 0, 7.5, 15)))
_SONAR_OFFSET_M = 0.027
_MARKER_OFFSET_M = 0.035
_SONAR_BIAS_M = 0.011
_DARK_COUNTS = (100, 115, 98, 120)
_LIGHT_COUNTS = (810, 790, 830, 800)
_OBSERVATION_SEEDS = {
    "straight_and_stop": 74011,
    "turn_and_reverse": 74012,
    "loop_with_slip": 74013,
    "dropout_and_resume": 74014,
}


def origin(pose, forward_offset_m):
    return (pose.x_m + forward_offset_m * math.cos(pose.yaw_rad),
            pose.y_m + forward_offset_m * math.sin(pose.yaw_rad))


def beam_hits(pose, walls, *, minimum_incidence):
    """Retain the nearest valid ray per finite surveyed surface."""
    center = origin(pose, _SONAR_OFFSET_M)
    hits = []
    for wall in walls:
        axis, tangent = wall.axis, 1 - wall.axis
        best = None
        for offset in _BEAM_RAD:
            direction = math.cos(pose.yaw_rad + offset), math.sin(pose.yaw_rad + offset)
            incidence = direction[axis]
            if abs(incidence) < minimum_incidence:
                continue
            distance = (wall.position_m - center[axis]) / incidence
            intersection = center[tangent] + distance * direction[tangent]
            if 0.03 <= distance <= 3.0 and wall.span[0] <= intersection <= wall.span[1]:
                if best is None or distance < best[0]:
                    best = distance, axis, incidence, wall
        if best is not None:
            hits.append(best)
    return sorted(hits, key=lambda hit: hit[:3])


def calibrate():
    """Fit the sensor zero and four reflectance channels on separate samples."""
    rng = random.Random(199)
    samples = [(distance + _SONAR_BIAS_M + rng.gauss(0, 0.012)) - distance
               for distance in (0.50, 1.25, 2.0) for _ in range(24)]
    dark, light = (
        tuple(median(rng.gauss(value, 9.0) for _ in range(32)) for value in target)
        for target in (_DARK_COUNTS, _LIGHT_COUNTS)
    )
    return median(samples), dark, light


def render_observations(truth, index, rng):
    """Render in a separate survey from ground truth before adding false returns."""
    echo = None
    echo_source = None
    if index % 20 == 0:
        hits = beam_hits(truth, _WALLS, minimum_incidence=0.05)
        if index % 180 == 100:
            # An unsurveyed nearby reflector. Its source is hidden from the matcher.
            echo = Echo(0.19 + rng.gauss(0, 0.012), 0.90)
        elif hits and index % 140 != 100:
            distance = hits[0][0]
            echo_source = hits[0][3]
            quality = 0.36 if index % 240 == 160 else 0.93
            echo = Echo(distance + _SONAR_BIAS_M + rng.gauss(0, 0.016), quality)
        else:
            echo = Echo(None, 0.0)

    raw = None
    marker_source = None
    if index % 4 == 0:
        center = origin(truth, _MARKER_OFFSET_M)
        direction = math.cos(truth.yaw_rad), math.sin(truth.yaw_rad)
        pattern = (1, 1, 1, 1)
        if index % 156 == 96:
            pattern = (1, 1, 1, 0)
        else:
            for marker in _MARKERS:
                s = marker.surface
                if (abs(direction[s.axis]) >= 0.7 and abs(center[s.axis] - s.position_m) <= 0.014
                        and s.span[0] <= center[1 - s.axis] <= s.span[1]):
                    pattern = marker.code if direction[s.axis] > 0 else marker.code[::-1]
                    marker_source = marker
                    break
        raw = tuple(rng.gauss((_DARK_COUNTS, _LIGHT_COUNTS)[bit][channel], 14.0)
                    for channel, bit in enumerate(pattern))
    return echo, raw, echo_source, marker_source


class MapTranslation:
    """Update an optional surveyed map translation while keeping odom immutable."""

    def __init__(self):
        self.offset = [0.0, 0.0]
        self.variance = [0.01, 0.01]
        self.last_us = 0

    def advance(self, time_us):
        interval = (time_us - self.last_us) * 1e-6
        self.last_us = time_us
        for axis in (0, 1):
            self.variance[axis] += 0.0007 * interval

    def pose(self, odom):
        return Pose(odom.x_m + self.offset[0], odom.y_m + self.offset[1], odom.yaw_rad)

    def correct(self, axis, innovation_m, noise_m):
        variance = self.variance[axis] + noise_m**2
        if abs(innovation_m) > 0.23 or innovation_m**2 > 9.0 * variance:
            return "innovation"
        gain = self.variance[axis] / variance
        self.offset[axis] += gain * innovation_m
        self.variance[axis] *= 1 - gain
        return "accepted"

    def sonar(self, odom, echo, bias, walls=_WALLS):
        if echo.range_m is None:
            return "no_echo", None
        if echo.quality < 0.65 or not 0.03 <= echo.range_m - bias <= 3.0:
            return "echo_quality", None
        hits = beam_hits(self.pose(odom), walls, minimum_incidence=0.70)
        if not hits:
            return "unknown_geometry", None
        if len(hits) > 1 and hits[1][0] - hits[0][0] < 0.065:
            return "ambiguous_geometry", None
        distance, axis, incidence, wall = hits[0]
        projected_innovation = (distance - (echo.range_m - bias)) * incidence
        return self.correct(axis, projected_innovation, 0.052), wall

    def marker(self, odom, raw, dark, light, markers=_MARKERS):
        normalized = tuple((value - lo) / (hi - lo) for value, lo, hi in zip(raw, dark, light))
        if any(0.35 < value < 0.65 for value in normalized):
            return "reflectance", None
        bits = tuple(int(value >= 0.65) for value in normalized)
        if bits == (1, 1, 1, 1):
            return "background", None
        pose = self.pose(odom)
        center = origin(pose, _MARKER_OFFSET_M)
        direction = math.cos(pose.yaw_rad), math.sin(pose.yaw_rad)
        matching = []
        for marker in markers:
            surface = marker.surface
            axis = surface.axis
            pattern = bits if direction[axis] > 0 else bits[::-1]
            if (pattern == marker.code and abs(direction[axis]) >= 0.7
                    and surface.span[0] <= center[1 - axis] <= surface.span[1]
                    and abs(surface.position_m - center[axis]) <= 0.20):
                matching.append(marker)
        if len(matching) != 1:
            return ("ambiguous_marker" if matching else "unknown_marker"), None
        match = matching[0]
        return "matched", match


def run_case(rows, samples, observations, calibration, enabled):
    offset = MapTranslation()
    sonar_counts, marker_counts = Counter(), Counter()
    wrong_sonar = wrong_rgb = 0
    last_marker = None
    local_sq, map_sq, timing = [], [], []
    bias, dark, light = calibration
    for row, sample, (echo, raw, echo_source, marker_source) in zip(rows, samples, observations, strict=True):
        if sample["time_us"] != row.time_us:
            raise ValueError("the frozen reference does not align with the survey recording")
        odom = Pose(**sample["pose"])
        start = perf_counter_ns()
        offset.advance(row.time_us)
        if "sonar" in enabled and echo is not None:
            result, wall = offset.sonar(odom, echo, bias)
            sonar_counts[result] += 1
            wrong_sonar += result == "accepted" and wall != echo_source
        if "rgb" in enabled and raw is not None:
            result, marker = offset.marker(odom, raw, dark, light)
            if marker is not None:
                if marker != last_marker:
                    s = marker.surface
                    center = origin(offset.pose(odom), _MARKER_OFFSET_M)
                    result = offset.correct(s.axis, s.position_m - center[s.axis], 0.027)
                    wrong_rgb += result == "accepted" and marker != marker_source
                else:
                    result = "repeat"
            last_marker = marker
            marker_counts[result] += 1
        mapped = offset.pose(odom)
        timing.append((perf_counter_ns() - start) / 1000)
        local_sq.append((odom.x_m - row.truth.x_m)**2 + (odom.y_m - row.truth.y_m)**2)
        map_sq.append((mapped.x_m - row.truth.x_m)**2 + (mapped.y_m - row.truth.y_m)**2)
    timing.sort()
    return {
        "odom_rmse_m": math.sqrt(math.fsum(local_sq) / len(local_sq)),
        "map_rmse_m": math.sqrt(math.fsum(map_sq) / len(map_sq)),
        "map_endpoint_error_m": math.sqrt(map_sq[-1]),
        "map_translation_m": offset.offset,
        "map_translation_variance_m2": offset.variance,
        "sonar": dict(sonar_counts),
        "rgb": dict(marker_counts),
        "accepted_wrong_associations": {"sonar": wrong_sonar, "rgb": wrong_rgb},
        "p99_correction_us_per_frame": timing[math.ceil(0.99 * len(timing)) - 1],
    }


def association_checks(calibration):
    bias, dark, light = calibration
    ambiguous_walls = (Surface(0, 1.0, (-2, 2)), Surface(1, 1.0, (-2, 2)))
    offset = MapTranslation()
    pose = Pose(0.0, 0.0, math.pi / 4)
    echo = Echo(1.0, 1.0)
    if offset.sonar(pose, echo, bias, ambiguous_walls)[0] != "ambiguous_geometry":
        raise RuntimeError("an equidistant wall pair led to a map correction")
    duplicate = (1, 0, 0, 1)
    raw = tuple((dark, light)[bit][i] for i, bit in enumerate(duplicate))
    if offset.marker(Pose(-0.25, 0, 0), raw, dark, light)[0] != "ambiguous_marker":
        raise RuntimeError("a duplicate surveyed marker led to a map correction")
    # A sonar range and quality identical to a surveyed return cannot identify its source.
    wall = Surface(0, 1.0, (-2, 2))
    alias = Echo(0.95 - _SONAR_OFFSET_M + bias, 0.93)
    result, _ = offset.sonar(Pose(0, 0, 0), alias, bias, (wall,))
    return {"equidistant_walls_rejected": True, "duplicate_marker_rejected": True,
            "unsurveyed_echo_matching_predicted_range_accepted": result == "accepted"}


def run(recordings, reference):
    calibration = calibrate()
    results = {}
    if reference["cases"].keys() != _OBSERVATION_SEEDS.keys():
        raise ValueError("use the four held-out F2 recordings")
    for name, seed in _OBSERVATION_SEEDS.items():
        samples = reference["cases"][name]
        rows = recordings[name]
        rng = random.Random(seed)
        observations = [render_observations(row.truth, i, rng) for i, row in enumerate(rows)]
        results[name] = {
            label: run_case(rows, samples, observations, calibration, enabled)
            for label, enabled in (("sonar", ("sonar",)), ("rgb", ("rgb",)), ("combined", ("sonar", "rgb")))
        }
    gates = {}
    for label in ("sonar", "rgb", "combined"):
        loop = results["loop_with_slip"][label]
        improved = loop["map_rmse_m"] <= 0.85 * loop["odom_rmse_m"]
        preserves = all(case[label]["map_rmse_m"] <= case[label]["odom_rmse_m"] + 0.010
                        for name, case in results.items() if name != "loop_with_slip")
        matched = all(not any(case[label]["accepted_wrong_associations"].values())
                      for case in results.values())
        gates[label] = improved and preserves and matched
    return {"cases": results, "association_checks": association_checks(calibration),
            "held_out_trajectory_gate_passed": gates}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--traces", required=True, type=Path)
    parser.add_argument("--reference", required=True, type=Path)
    args = parser.parse_args()
    recordings = load_inputs(args.traces)
    with args.reference.open(encoding="utf-8") as file:
        reference = json.load(file)
    if (reference.get("format") != "openmbot.planar_ekf_reference"
            or reference.get("input_trace_sha256") != hashlib.sha256(args.traces.read_bytes()).hexdigest()):
        raise ValueError("use the frozen float64 reference matching the trace digest")
    print(json.dumps(run(recordings, reference), indent=2, allow_nan=False))


if __name__ == "__main__":
    main()
