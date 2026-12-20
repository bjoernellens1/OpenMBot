"""Procedural wide-open Gazebo Harmonic worlds with many random small objects (Refs #127).

Generates seeded wide-open SDF arenas (8 m x 8 m, far exceeding the 3.0 m ultrasonic range so
genuine open-horizon clear paths exist everywhere) populated with many small cylinders (posts/legs)
and randomly oriented small boxes (crates/blocks). Runs live closed-loop Gazebo Harmonic trials
using real DART physics, the native wheel-drive C++ plugin, 200 Hz IMU + GroundESKF, and Gazebo's
19x19 GPU wide-cone specular ultrasonic sensor (`sim.gazebo.bench.echo`), then benchmarks all
probabilistic mappers (`M0..M3_kinematic_nf`) on the identical recorded Gazebo sensor traces.

Pure simulation — zero physical robot actuation.
"""
from __future__ import annotations

import argparse
from dataclasses import asdict, dataclass
import json
import math
from pathlib import Path
import time
import xml.etree.ElementTree as ET

import numpy as np

from openmbot.model import mbot2_spec as spec
from openmbot.probabilistic_map import (
    EvidentialSonarMap,
    ForwardModelEMMap,
    extract_clear_path_view,
)
from openmbot.slam_lines import SENSOR_FORWARD_M, wrap
from openmbot.sparse_map import MAX_RANGE_M, SparseMap
from sim.gazebo import generate
from sim.gazebo.nav import FusedOdometry, yaw_of
from sim.gazebo.nav_geometry import Box, footprint_clearance


OBJ_H = 0.36
DEFAULT_BOUNDS = (-2.2, 5.8, -4.0, 4.0)  # 8 m x 8 m wide-open arena


@dataclass(frozen=True)
class SmallObject:
    """Procedural small obstacle (cylinder post or oriented small box)."""

    name: str
    kind: str       # "cylinder" | "box"
    x: float
    y: float
    radius_m: float  # cylinder radius or box circumradius / half-width
    w_m: float       # box x-size (or 2*radius for cylinder)
    d_m: float       # box y-size (or 2*radius for cylinder)
    yaw: float
    height_m: float = OBJ_H


def generate_small_objects(
    *,
    seed: int,
    n_objects: int = 20,
    bounds: tuple[float, float, float, float] = DEFAULT_BOUNDS,
    spawn_clear_m: float = 0.52,
    min_pair_gap_m: float = 0.44,
    cylinder_fraction: float = 0.55,
) -> tuple[SmallObject, ...]:
    """Generate `n_objects` random small cylinders & oriented boxes in wide-open space.

    Concentrates ~65% of objects within a 3.6 m exploration field around the robot spawn so the
    3.0 m ultrasonic sensor encounters rich near/mid/far small-object clutter while still leaving
    authentic >3.0 m open clear-path corridors between clusters.
    """
    rng = np.random.default_rng(int(seed))
    x0, x1, y0, y1 = bounds
    margin = 0.45
    objs: list[SmallObject] = []
    attempts = 0
    max_attempts = max(400, n_objects * 60)

    while len(objs) < n_objects and attempts < max_attempts:
        attempts += 1
        is_cyl = rng.random() < cylinder_fraction
        if is_cyl:
            rad = float(rng.uniform(0.035, 0.085))  # 7..17 cm diameter posts/pillars
            w_m = d_m = 2.0 * rad
            eff_r = rad
            yaw = 0.0
            kind = "cylinder"
        else:
            w_m = float(rng.uniform(0.09, 0.24))
            d_m = float(rng.uniform(0.09, 0.24))
            rad = 0.5 * math.hypot(w_m, d_m)
            eff_r = rad
            yaw = float(rng.uniform(-math.pi, math.pi))
            kind = "box"

        # Bias 65% of objects into the active 0.55..3.4 m field (creating near/mid/far layers & gaps)
        # and 35% further out across the full 8 m x 8 m open arena.
        if rng.random() < 0.68:
            dist = float(rng.uniform(spawn_clear_m + eff_r + 0.05, 3.35))
            ang = float(rng.uniform(-math.pi, math.pi))
            ox = dist * math.cos(ang)
            oy = dist * math.sin(ang)
        else:
            ox = float(rng.uniform(x0 + margin, x1 - margin))
            oy = float(rng.uniform(y0 + margin, y1 - margin))

        if not (x0 + margin <= ox <= x1 - margin and y0 + margin <= oy <= y1 - margin):
            continue
        if math.hypot(ox, oy) < spawn_clear_m + eff_r:
            continue
        # Ensure navigable gaps between most objects (allow occasional tight pairs >= 0.44 m edge-to-edge)
        too_close = False
        for prev in objs:
            center_d = math.hypot(ox - prev.x, oy - prev.y)
            if center_d < (eff_r + prev.radius_m + min_pair_gap_m):
                too_close = True
                break
        if too_close:
            continue

        objs.append(
            SmallObject(
                name=f"obj_{len(objs):02d}_{kind[:3]}",
                kind=kind,
                x=round(ox, 4),
                y=round(oy, 4),
                radius_m=round(eff_r, 4),
                w_m=round(w_m, 4),
                d_m=round(d_m, 4),
                yaw=round(yaw, 4),
                height_m=OBJ_H,
            )
        )
    return tuple(objs)


def _add_cylinder_stage(world, obj: SmallObject) -> None:
    model = generate.element(world, "model", name=obj.name)
    generate.element(model, "static", "true")
    generate.element(model, "pose", (obj.x, obj.y, obj.height_m / 2.0, 0, 0, 0))
    link = generate.element(model, "link", name="surface")
    geom = {"cylinder": {"radius": obj.radius_m, "length": obj.height_m}}
    generate.shape(link, "paint", geom, color=(0.82, 0.45, 0.22, 1.0))
    generate.shape(link, "surface", geom, friction=0.8)


def build_procedural_world(
    out_sdf: Path,
    *,
    seed: int = 101,
    n_objects: int = 20,
    bounds: tuple[float, float, float, float] = DEFAULT_BOUNDS,
    rtf: float = 2.0,
) -> dict[str, object]:
    """Write a Gazebo Harmonic SDF world + sidecar JSON metadata for a wide-open small-object field."""
    out_sdf = Path(out_sdf)
    out_sdf.parent.mkdir(parents=True, exist_ok=True)
    objs = generate_small_objects(seed=seed, n_objects=n_objects, bounds=bounds)

    tree = generate.build((0.0055, 0.012, 0.00006), None, 0.145, 0.115, 0.11)
    world = tree.getroot().find("world")
    for model in list(world.findall("model")):
        if model.get("name") != "openmbot":
            world.remove(model)
    world.find("physics/real_time_factor").text = str(rtf)
    # Strip cameras for fast headless GPU sonar + physics execution
    robot_model = world.find("model[@name='openmbot']")
    for sensor in list(robot_model.findall(".//sensor")):
        if sensor.get("type") == "camera":
            for link in robot_model.findall("link"):
                if sensor in list(link):
                    link.remove(sensor)

    x0, x1, y0, y1 = bounds
    # Wide open floor (no close boundary walls — outer fence far outside at +2 m beyond arena)
    generate.stage(
        world,
        "open_floor",
        ((x0 + x1) / 2.0, (y0 + y1) / 2.0, -0.025, 0, 0, 0),
        (x1 - x0 + 4.0, y1 - y0 + 4.0, 0.05),
        (0.24, 0.26, 0.28, 1.0),
        friction=0.76,
    )
    for obj in objs:
        if obj.kind == "cylinder":
            _add_cylinder_stage(world, obj)
        else:
            generate.stage(
                world,
                obj.name,
                (obj.x, obj.y, obj.height_m / 2.0, 0, 0, obj.yaw),
                (obj.w_m, obj.d_m, obj.height_m),
                (0.30, 0.56, 0.68, 1.0),
                friction=0.8,
            )

    ET.indent(tree.getroot())
    tree.write(out_sdf, encoding="utf-8", xml_declaration=True)
    meta = {
        "schema_version": "openmbot.gazebo_procedural_clutter.world.v1",
        "seed": int(seed),
        "n_objects": len(objs),
        "bounds": [float(v) for v in bounds],
        "objects": [asdict(o) for o in objs],
    }
    out_sdf.with_suffix(".json").write_text(json.dumps(meta, indent=2) + "\n", encoding="utf-8")
    return meta


def object_surface_distance(wx: float, wy: float, objects: list[dict[str, object]]) -> float:
    """Exact 2D signed/unsigned distance from (wx, wy) to the nearest small object surface."""
    best = math.inf
    for o in objects:
        dx = wx - float(o["x"])
        dy = wy - float(o["y"])
        if o["kind"] == "cylinder":
            d = max(0.0, math.hypot(dx, dy) - float(o["radius_m"]))
        else:
            c = math.cos(-float(o["yaw"]))
            s = math.sin(-float(o["yaw"]))
            lx = c * dx - s * dy
            ly = s * dx + c * dy
            hx = 0.5 * float(o["w_m"])
            hy = 0.5 * float(o["d_m"])
            d = math.hypot(max(0.0, abs(lx) - hx), max(0.0, abs(ly) - hy))
        if d < best:
            best = d
    return best


def gt_polar_clear_reach_objects(
    objects: list[dict[str, object]],
    pose_xyyaw: tuple[float, float, float],
    bearings_rad: np.ndarray | tuple[float, ...],
    *,
    robot_radius_m: float = 0.145,
    max_range_m: float = MAX_RANGE_M,
    step_m: float = 0.04,
) -> np.ndarray:
    """Exact ground-truth robot-width clear-path horizon through the procedural small objects."""
    rx, ry, _ = pose_xyyaw
    dists = np.arange(0.08, max_range_m + 1e-9, step_m)
    out = np.full(len(bearings_rad), max_range_m, dtype=np.float64)
    for i, b in enumerate(bearings_rad):
        cb, sb = math.cos(float(b)), math.sin(float(b))
        for d in dists:
            wx = rx + float(d) * cb
            wy = ry + float(d) * sb
            if object_surface_distance(wx, wy, objects) <= robot_radius_m:
                out[i] = float(d)
                break
    return out


def run_gazebo_exploration(
    world_json: Path,
    outdir: Path,
    *,
    sim_duration_s: float = 42.0,
    host_timeout_s: float = 240.0,
) -> dict[str, object]:
    """Drive live Gazebo Harmonic in a procedural small-object field using ForwardModelEM + PolarClearPathView."""
    from sim.gazebo.bench import Bench

    outdir = Path(outdir)
    outdir.mkdir(parents=True, exist_ok=True)
    meta = json.loads(Path(world_json).read_text(encoding="utf-8"))
    bounds = tuple(float(v) for v in meta["bounds"])
    objs = meta["objects"]
    boxes = [
        Box(float(o["x"]), float(o["y"]), float(o["w_m"]), float(o["d_m"]), float(o["yaw"]), str(o["name"]))
        for o in objs
    ]

    fused = FusedOdometry(gravity=True)
    em_live = ForwardModelEMMap(bounds, res=0.04, near_far_stratified=True, kinematic_cone_edge=True)

    raw_path = outdir / "raw-sensors.jsonl"
    stream_path = outdir / "sonar-odom.jsonl"
    raw_f = raw_path.open("w", encoding="utf-8")
    stream_f = stream_path.open("w", encoding="utf-8")
    bench = Bench(raw_f)

    deadline = time.monotonic() + 45.0
    while bench.clock <= 0:
        if time.monotonic() > deadline:
            raise TimeoutError("no Gazebo truth samples")
        time.sleep(0.01)

    wall0 = time.monotonic()
    cursor = {"imu": 0, "wheels": 0, "sonar": 0}
    warmup_end = bench.clock + 2.4
    fused.calibrate_until = warmup_end
    sim_start = warmup_end
    last_step = -1.0
    last_em_t = -1.0
    last_log = -1.0
    last_truth = None

    # Exploratory clear-path state machine:
    # 1) Initial 360 deg sweep (7.0 s) to map surrounding small objects and find farthest clear corridor.
    # 2) Drive along best_clear_heading_rad (up to 6.5 s or until near blocker < 0.48 m), then re-sweep 360 deg
    #    at the new viewpoint to build parallax and expose new near/far small objects & long corridors!
    phase = "sweep"
    phase_end = warmup_end + 7.2
    target_yaw = 0.0
    latest_sonar: float | None = None
    sweep_count = 0
    sonar_samples = 0
    none_echoes = 0
    path_m = 0.0
    min_clearance = math.inf
    contact_samples = 0
    eval_poses: list[list[float]] = []

    def truth_now():
        with bench.lock:
            rows = bench.samples.get("truth")
            return rows[-1] if rows else None

    def consume(now: float) -> None:
        nonlocal latest_sonar, sonar_samples, none_echoes
        with bench.lock:
            fresh = {}
            for kind in cursor:
                rows = bench.samples.get(kind, [])
                end = cursor[kind]
                while end < len(rows) and rows[end][0] <= now:
                    end += 1
                fresh[kind] = rows[cursor[kind]:end]
                cursor[kind] = end
        events = (
            [(t, 0, "wheels", v) for t, v in fresh["wheels"]]
            + [(t, 1, "imu", v) for t, v in fresh["imu"]]
            + [(t, 2, "sonar", v) for t, v in fresh["sonar"]]
        )
        for t, _, kind, value in sorted(events, key=lambda e: e[:2]):
            if kind == "wheels":
                fused.on_wheels(t, value)
            elif kind == "imu":
                fused.on_imu(t, *value)
            else:
                if now < warmup_end or fused.pose is None:
                    continue
                _, ox, oy, oyaw = fused.pose
                sx = ox + SENSOR_FORWARD_M * math.cos(oyaw)
                sy = oy + SENSOR_FORWARD_M * math.sin(oyaw)
                latest_sonar = value
                sonar_samples += 1
                if value is None:
                    none_echoes += 1
                em_live.add_sample(t, sx, sy, oyaw, value, pivot=(ox, oy))
                tr = truth_now()
                tp = None if tr is None else [round(float(tr[1][0]), 4), round(float(tr[1][1]), 4), round(yaw_of(tr[1]), 4)]
                stream_f.write(
                    json.dumps(
                        {
                            "t": round(float(t), 4),
                            "odom": [round(ox, 4), round(oy, 4), round(oyaw, 4)],
                            "sensor": [round(sx, 4), round(sy, 4), round(oyaw, 4)],
                            "range_m": None if value is None else round(float(value), 4),
                            "truth": tp,
                            "phase": phase,
                        }
                    )
                    + "\n"
                )

    try:
        while True:
            now = bench.clock
            if time.monotonic() - wall0 > host_timeout_s:
                break
            consume(now)
            if now < warmup_end:
                bench.send(0.0, 0.0)
                time.sleep(0.005)
                continue
            if now - sim_start >= sim_duration_s:
                break

            if now - last_step >= 0.02:
                last_step = now
                if fused.pose is None:
                    bench.send(0.0, 0.0)
                else:
                    _, ox, oy, oyaw = fused.pose
                    if phase == "sweep":
                        bench.send(0.0, 0.92)
                        if now >= phase_end:
                            sweep_count += 1
                            em_live.solve_em(n_iters=5)
                            view = extract_clear_path_view(
                                em_live, (ox, oy, oyaw), bounds=bounds, res=0.04, robot_radius_m=0.145, n_bins=72
                            )
                            target_yaw = view.best_clear_heading_rad
                            tr = truth_now()
                            if tr is not None:
                                eval_poses.append([round(float(tr[1][0]), 4), round(float(tr[1][1]), 4), round(yaw_of(tr[1]), 4)])
                            phase = "align"
                            phase_end = now + 3.2
                    elif phase == "align":
                        err = wrap(target_yaw - oyaw)
                        if abs(err) <= math.radians(7.0) or now >= phase_end:
                            phase = "drive"
                            phase_end = now + 5.2
                            bench.send(0.0, 0.0)
                        else:
                            bench.send(0.0, float(np.clip(1.6 * err, -0.95, 0.95)))
                    elif phase == "drive":
                        # Refresh clear-path view at 2 Hz while driving to steer around near small objects
                        if now - last_em_t >= 0.50:
                            last_em_t = now
                            em_live.solve_em(n_iters=3)
                            view = extract_clear_path_view(
                                em_live,
                                (ox, oy, oyaw),
                                bounds=bounds,
                                res=0.04,
                                robot_radius_m=0.145,
                                n_bins=36,
                                fov_rad=math.radians(120.0),
                            )
                            target_yaw = view.best_clear_heading_rad
                        # Safety brake if any near small object is within 0.44 m ahead or arena edge approached
                        near_edge = (
                            ox < bounds[0] + 0.8 or ox > bounds[1] - 0.8 or oy < bounds[2] + 0.8 or oy > bounds[3] - 0.8
                        )
                        if (latest_sonar is not None and latest_sonar <= 0.44) or near_edge or now >= phase_end:
                            phase = "backoff" if (latest_sonar is not None and latest_sonar <= 0.44) else "sweep"
                            phase_end = now + (0.85 if phase == "backoff" else 6.8)
                            bench.send(0.0, 0.0)
                        else:
                            err = wrap(target_yaw - oyaw)
                            w_cmd = float(np.clip(1.4 * err, -0.75, 0.75))
                            v_cmd = 0.22 * max(0.3, math.cos(err))
                            bench.send(v_cmd, w_cmd)
                    elif phase == "backoff":
                        bench.send(-0.14, 0.0)
                        if now >= phase_end:
                            phase = "sweep"
                            phase_end = now + 6.8

            tr = truth_now()
            if tr is not None and now - last_log >= 0.05:
                last_log = now
                p = tr[1]
                yaw = yaw_of(p)
                if last_truth is not None:
                    path_m += math.hypot(p[0] - last_truth[0], p[1] - last_truth[1])
                last_truth = p
                clr = footprint_clearance(boxes, p[0], p[1], yaw)
                min_clearance = min(min_clearance, clr)
                if clr <= 0.004:
                    contact_samples += 1
            time.sleep(0.004)
    finally:
        bench.send(0.0, 0.0)
        time.sleep(0.15)
        stream_f.close()
        bench.close_trace()

    summary = {
        "world_seed": meta["seed"],
        "n_objects": meta["n_objects"],
        "sim_duration_s": round(float(bench.clock - sim_start), 2),
        "sonar_samples": sonar_samples,
        "none_echo_fraction": round(none_echoes / max(sonar_samples, 1), 4),
        "sweeps_completed": sweep_count,
        "path_length_m": round(path_m, 3),
        "min_clearance_m": round(min_clearance, 4) if math.isfinite(min_clearance) else None,
        "contact_samples": contact_samples,
        "eval_poses": eval_poses,
        "live_kinematic_events": dict(em_live.kinematic_events),
        "live_noecho_open": em_live.noecho_open_count,
        "live_noecho_specular": em_live.noecho_specular_count,
    }
    (outdir / "run-summary.json").write_text(json.dumps(summary, indent=2) + "\n", encoding="utf-8")
    return summary


def evaluate_gazebo_run(
    world_json: Path,
    run_dir: Path,
    *,
    res: float = 0.04,
) -> dict[str, object]:
    """Replay a recorded Gazebo sensor stream through M0..M3_kinematic_nf and score vs exact SDF ground truth."""
    meta = json.loads(Path(world_json).read_text(encoding="utf-8"))
    summary = json.loads((Path(run_dir) / "run-summary.json").read_text(encoding="utf-8"))
    bounds = tuple(float(v) for v in meta["bounds"])
    objs = meta["objects"]
    x0, x1, y0, y1 = bounds
    nx = int(math.ceil((x1 - x0) / res))
    ny = int(math.ceil((y1 - y0) / res))

    records = [
        json.loads(line)
        for line in (Path(run_dir) / "sonar-odom.jsonl").read_text(encoding="utf-8").splitlines()
        if line.strip()
    ]
    if not records:
        raise ValueError(f"Empty sonar-odom stream in {run_dir}")

    # Determine which ground-truth small objects were actually observed by the Gazebo sonar sensor
    observed_objs: set[str] = set()
    observed_near: set[str] = set()
    observed_far: set[str] = set()
    for rec in records:
        r = rec["range_m"]
        tr = rec["truth"]
        if r is None or tr is None:
            continue
        sx = tr[0] + SENSOR_FORWARD_M * math.cos(tr[2])
        sy = tr[1] + SENSOR_FORWARD_M * math.sin(tr[2])
        for o in objs:
            dx, dy = float(o["x"]) - sx, float(o["y"]) - sy
            d_c = math.hypot(dx, dy) - float(o["radius_m"])
            ang = abs(wrap(math.atan2(dy, dx) - tr[2]))
            if ang <= math.radians(17.0) and abs(d_c - r) <= 0.14:
                observed_objs.add(str(o["name"]))
                if r <= 1.00:
                    observed_near.add(str(o["name"]))
                elif r >= 1.75:
                    observed_far.add(str(o["name"]))

    eval_poses = summary.get("eval_poses") or [[0.0, 0.0, 0.0]]
    methods = ("M0_sparse_default", "M1_sparse_tuned", "M2_evidential_ds", "M3_forward_em_v1", "M3_forward_em_kinematic_nf")
    out_methods: dict[str, dict[str, object]] = {}

    for mid in methods:
        t0 = time.perf_counter()
        if mid == "M0_sparse_default":
            mp = SparseMap(resolution_m=res)
        elif mid == "M1_sparse_tuned":
            mp = SparseMap.tuned(resolution_m=res) if hasattr(SparseMap, "tuned") else SparseMap(resolution_m=res, sigma_div=5.5, l_free=1.05)
        elif mid == "M2_evidential_ds":
            mp = EvidentialSonarMap(bounds, res=res)
        elif mid == "M3_forward_em_v1":
            mp = ForwardModelEMMap(bounds, res=res, max_beams=1200, near_far_stratified=False, kinematic_cone_edge=False)
        else:
            mp = ForwardModelEMMap(bounds, res=res, max_beams=1200, near_far_stratified=True, kinematic_cone_edge=True)

        for rec in records:
            sx, sy, syaw = rec["sensor"]
            ox, oy, _ = rec["odom"]
            mp.add_sample(float(rec["t"]), float(sx), float(sy), float(syaw), rec["range_m"], pivot=(float(ox), float(oy)))

        if isinstance(mp, ForwardModelEMMap):
            mp.solve_em(n_iters=5)
            occ = mp.occupied_mask()
        elif isinstance(mp, EvidentialSonarMap):
            occ = mp.occupied_mask()
        else:
            occ = np.zeros((ny, nx), dtype=bool)
            ox_i = int(math.floor(x0 / res))
            oy_i = int(math.floor(y0 / res))
            for (bx, by), blk in mp.blocks.items():
                lg = blk[4].reshape(16, 16)
                hits = blk[5].reshape(16, 16)
                m = (lg >= 1.2) & (hits >= 2)
                if not m.any():
                    continue
                jy, jx = np.nonzero(m)
                ix_g = bx * 16 + jx - ox_i
                iy_g = by * 16 + jy - oy_i
                ok = (ix_g >= 0) & (ix_g < nx) & (iy_g >= 0) & (iy_g < ny)
                occ[iy_g[ok], ix_g[ok]] = True
        dt_ms = (time.perf_counter() - t0) * 1e3

        # Score cell-level precision & surface error vs exact Gazebo small objects
        iy, ix = np.nonzero(occ)
        tp = fp = 0
        errs_cm = []
        pred_xy = []
        for r_i, c_i in zip(iy.tolist(), ix.tolist()):
            wx = x0 + (c_i + 0.5) * res
            wy = y0 + (r_i + 0.5) * res
            pred_xy.append((wx, wy))
            d = object_surface_distance(wx, wy, objs)
            errs_cm.append(d * 100.0)
            if d <= 0.11:
                tp += 1
            else:
                fp += 1
        prec = tp / max(tp + fp, 1)

        # Object-level recall across all observed small objects
        detected_objs = set()
        if pred_xy:
            px_a = np.asarray([p[0] for p in pred_xy])
            py_a = np.asarray([p[1] for p in pred_xy])
            for o in objs:
                name = str(o["name"])
                if name not in observed_objs:
                    continue
                d_min = float(np.min(np.hypot(px_a - float(o["x"]), py_a - float(o["y"])))) - float(o["radius_m"])
                if d_min <= 0.14:
                    detected_objs.add(name)
        obj_rec = len(detected_objs) / max(len(observed_objs), 1)
        near_rec = len(detected_objs & observed_near) / max(len(observed_near), 1) if observed_near else 1.0
        far_rec = len(detected_objs & observed_far) / max(len(observed_far), 1) if observed_far else 1.0
        f1 = (2.0 * prec * obj_rec / max(prec + obj_rec, 1e-9)) if (prec + obj_rec) > 0 else 0.0

        # Evaluate PolarClearPathView at recorded sweep viewpoints vs Gazebo ground truth
        vclear_ratios = []
        max_vclears = []
        vclear_maes = []
        unsafe_bins = 0
        total_gaps = 0
        for pose in eval_poses:
            view = extract_clear_path_view(mp, tuple(pose), bounds=bounds, res=res, n_bins=72)
            gt_r = gt_polar_clear_reach_objects(objs, tuple(pose), view.bearings_rad)
            vc = np.asarray(view.verified_clear_m, dtype=np.float64)
            vclear_ratios.append(min(1.0, view.max_verified_clear_m / max(float(gt_r.max()), 1e-6)))
            max_vclears.append(view.max_verified_clear_m)
            vclear_maes.append(float(np.mean(np.abs(vc - gt_r))) * 100.0)
            unsafe_bins += int(np.sum((vc - gt_r) > 0.16))
            total_gaps += len(view.passable_gaps)

        # Map-conditioned single-echo localization error vs naive beam center (0 deg) on real Gazebo hits
        map_loc_errs = []
        naive_loc_errs = []
        if isinstance(mp, ForwardModelEMMap):
            for rec in records[::4]:
                r = rec["range_m"]
                if r is None or r > 2.6:
                    continue
                sx, sy, syaw = rec["sensor"]
                loc = mp.localize_echo_on_map(float(sx), float(sy), float(syaw), float(r))
                if loc is not None and loc.outlier_prob < 0.50:
                    map_loc_errs.append(object_surface_distance(loc.map_x_m, loc.map_y_m, objs) * 100.0)
                    nx_p = float(sx) + float(r) * math.cos(float(syaw))
                    ny_p = float(sy) + float(r) * math.sin(float(syaw))
                    naive_loc_errs.append(object_surface_distance(nx_p, ny_p, objs) * 100.0)

        row: dict[str, object] = {
            "cell_precision": round(prec, 4),
            "object_recall": round(obj_rec, 4),
            "near_object_recall": round(near_rec, 4),
            "far_object_recall": round(far_rec, 4),
            "f1": round(f1, 4),
            "tp_cells": tp,
            "fp_cells": fp,
            "med_err_cm": round(float(np.median(errs_cm)), 2) if errs_cm else 99.0,
            "p90_err_cm": round(float(np.percentile(errs_cm, 90)), 2) if errs_cm else 99.0,
            "mean_max_verified_clear_m": round(float(np.mean(max_vclears)), 3),
            "clear_horizon_ratio": round(float(np.mean(vclear_ratios)), 4),
            "polar_vclear_mae_cm": round(float(np.mean(vclear_maes)), 2),
            "unsafe_overshoot_bins": unsafe_bins,
            "passable_gaps": total_gaps,
            "runtime_ms": round(dt_ms, 2),
        }
        if map_loc_errs:
            row["map_echo_loc_med_err_cm"] = round(float(np.median(map_loc_errs)), 2)
            row["naive_center_med_err_cm"] = round(float(np.median(naive_loc_errs)), 2)
            row["map_echo_loc_p90_err_cm"] = round(float(np.percentile(map_loc_errs, 90)), 2)
            row["naive_center_p90_err_cm"] = round(float(np.percentile(naive_loc_errs, 90)), 2)
        if isinstance(mp, ForwardModelEMMap):
            row["kinematic_events"] = dict(mp.kinematic_events)
            row["noecho_open_count"] = mp.noecho_open_count
            row["noecho_specular_count"] = mp.noecho_specular_count
        out_methods[mid] = row

    return {
        "world_seed": meta["seed"],
        "n_objects_total": meta["n_objects"],
        "n_objects_observed": len(observed_objs),
        "n_near_observed": len(observed_near),
        "n_far_observed": len(observed_far),
        "run_summary": summary,
        "methods": out_methods,
    }


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    sub = ap.add_subparsers(dest="cmd", required=True)

    w = sub.add_parser("world", help="generate procedural wide-open small-object Gazebo SDF + JSON")
    w.add_argument("--seed", type=int, default=101)
    w.add_argument("--n-objects", type=int, default=20)
    w.add_argument("--rtf", type=float, default=2.0)
    w.add_argument("--out", type=Path, required=True)

    r = sub.add_parser("run", help="run live Gazebo Harmonic exploration against a running gz sim server")
    r.add_argument("--world-json", type=Path, required=True)
    r.add_argument("--out", type=Path, required=True)
    r.add_argument("--duration", type=float, default=42.0)

    e = sub.add_parser("eval", help="evaluate M0..M3_kinematic_nf on recorded Gazebo procedural clutter runs")
    e.add_argument("--worlds", type=Path, nargs="+", required=True)
    e.add_argument("--runs", type=Path, nargs="+", required=True)
    e.add_argument("--out", type=Path, required=True)

    args = ap.parse_args(argv)
    if args.cmd == "world":
        meta = build_procedural_world(args.out, seed=args.seed, n_objects=args.n_objects, rtf=args.rtf)
        print(f"Generated {args.out} ({meta['n_objects']} small objects, seed={meta['seed']})")
    elif args.cmd == "run":
        s = run_gazebo_exploration(args.world_json, args.out, sim_duration_s=args.duration)
        print(json.dumps(s, indent=2))
    elif args.cmd == "eval":
        per_world = [evaluate_gazebo_run(wj, rd) for wj, rd in zip(args.worlds, args.runs)]
        methods = tuple(per_world[0]["methods"].keys())
        agg = {}
        for mid in methods:
            rows = [w["methods"][mid] for w in per_world]
            agg[mid] = {
                "mean_cell_precision": round(float(np.mean([x["cell_precision"] for x in rows])), 4),
                "mean_object_recall": round(float(np.mean([x["object_recall"] for x in rows])), 4),
                "mean_near_object_recall": round(float(np.mean([x["near_object_recall"] for x in rows])), 4),
                "mean_far_object_recall": round(float(np.mean([x["far_object_recall"] for x in rows])), 4),
                "mean_f1": round(float(np.mean([x["f1"] for x in rows])), 4),
                "total_fp_cells": int(sum(x["fp_cells"] for x in rows)),
                "mean_med_err_cm": round(float(np.mean([x["med_err_cm"] for x in rows])), 2),
                "mean_p90_err_cm": round(float(np.mean([x["p90_err_cm"] for x in rows])), 2),
                "mean_max_verified_clear_m": round(float(np.mean([x["mean_max_verified_clear_m"] for x in rows])), 3),
                "mean_clear_horizon_ratio": round(float(np.mean([x["clear_horizon_ratio"] for x in rows])), 4),
                "mean_polar_vclear_mae_cm": round(float(np.mean([x["polar_vclear_mae_cm"] for x in rows])), 2),
                "total_unsafe_overshoot_bins": int(sum(x["unsafe_overshoot_bins"] for x in rows)),
                "total_passable_gaps": int(sum(x["passable_gaps"] for x in rows)),
                "mean_runtime_ms": round(float(np.mean([x["runtime_ms"] for x in rows])), 2),
            }
            if all("map_echo_loc_med_err_cm" in x for x in rows):
                agg[mid]["mean_map_echo_loc_med_err_cm"] = round(float(np.mean([x["map_echo_loc_med_err_cm"] for x in rows])), 2)
                agg[mid]["mean_naive_center_med_err_cm"] = round(float(np.mean([x["naive_center_med_err_cm"] for x in rows])), 2)
                agg[mid]["mean_map_echo_loc_p90_err_cm"] = round(float(np.mean([x["map_echo_loc_p90_err_cm"] for x in rows])), 2)
                agg[mid]["mean_naive_center_p90_err_cm"] = round(float(np.mean([x["naive_center_p90_err_cm"] for x in rows])), 2)
        report = {
            "schema_version": "openmbot.gazebo_procedural_clutter.benchmark.v1",
            "simulation_only": True,
            "simulator": "Gazebo Harmonic (localhost/openmbot-gazebo:jazzy, DART + 19x19 GPU specular sonar)",
            "esp32_lx6_runtime_cycles_measured": False,
            "n_worlds": len(per_world),
            "aggregate_by_method": agg,
            "per_world": per_world,
        }
        args.out.parent.mkdir(parents=True, exist_ok=True)
        args.out.write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
        print(json.dumps(agg, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
