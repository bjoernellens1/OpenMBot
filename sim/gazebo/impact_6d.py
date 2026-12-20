"""Gazebo 6D impact scenario exporter, contact-log parser, and synthetic dataset harness.

Provides H0/H1 simulation tooling consolidated under OpenMBot C5 (Refs #127):
  * Generates Gazebo Harmonic SDF 1.10 worlds reusing :mod:`sim.gazebo.generate`
    with IMU mounted at :data:`openmbot.model.mbot2_spec.IMU_XYZ`, contact sensors
    on all chassis envelopes, and static + dynamic impact fixtures (all 7 dynamic
    experiment templates plus static bumper strikes and negative controls).
  * Ingests live Gazebo JSONL contact+IMU+encoder traces via
    :func:`parse_gazebo_contact_log` (labelled ``source_backend="gazebo_contact_log"``).
  * Generates deterministic randomized rigid-body 6D impact and negative-control
    datasets via :func:`generate_synthetic_trial` / :func:`generate_benchmark_dataset`
    (labelled ``source_backend="rigid_body_synthetic"``) using exact
    :data:`openmbot.model.mass_properties.ASSEMBLED` inertia and ``IMU_XYZ``
    lever-arm kinematics, saved in OpenMBot's pickle-free ``ring`` NPZ + JSON format.
  * Runs the H5 A0-A5 sensor ablation and clean/200 Hz/90 Hz noise-sensitivity
    benchmarks via CLI (``python3 -m sim.gazebo.impact_6d``).

Synthetic rigid-body data is always strictly separated from Gazebo contact logs
and physical hardware captures via ``source_backend``.
"""
from __future__ import annotations

import argparse
from dataclasses import asdict, dataclass
import json
import math
from pathlib import Path
from typing import Mapping, Sequence
import xml.etree.ElementTree as ET

import numpy as np

from openmbot.impact import ATTITUDE_VALID, IMU_CLIPPED, WHEEL_FRESH
from openmbot.impact_6d import (
    ABLATION_MODES,
    ACCEL_SCALE_2G,
    ACCEL_SCALE_8G,
    GRAVITY_M_S2,
    GYRO_SCALE_500DPS,
    MATERIAL_ACOUSTICS,
    AcousticChannelConfig,
    MBot2RigidBody,
    WindowConfig,
    build_cad_surface_grid,
    classify_sector,
    evaluate_ablation_suite,
    ring_dtype,
    simulate_acoustic_level1,
)
from openmbot.impact_estimators import compare_three_estimator_families
from openmbot.impact_sensor_model import (
    DEFAULT_EVIDENCE_DIR,
    ContactForceChannel,
    ContactTrace,
    MeasurementConditionedSensorModel,
    inventory_physical_recordings,
)
from openmbot.model import mbot2_spec as spec
from sim.gazebo import generate as gz_gen


SOURCE_GAZEBO_LOG = "gazebo_contact_log"
SOURCE_RIGID_SYNTHETIC = "rigid_body_synthetic"

# All scenario templates: static wall hits, all 7 dynamic templates, and negative controls.
STATIC_CONTACT_SCENARIOS = (
    "front_collision",
    "front_oblique",
    "corner_rotation",
    "side_collision",
    "rear_collision",
)
DYNAMIC_EXPERIMENT_TEMPLATES = (
    "stationary_struck",        # 1. Stationary robot struck by moving object
    "moving_struck_laterally",  # 2. Moving robot struck laterally
    "rotating_struck_externally",  # 3. Rotating robot struck externally
    "top_chassis_contact",      # 4. Object contacting top of chassis (full 3D observability)
    "sustained_external_push",  # 5. Sustained external push (zero motor command)
    "multi_rapid_contacts",     # 6. Multiple simultaneous/rapid contacts (limitation eval)
    "loud_non_contact_sound",   # 7. Loud acoustic event without physical contact (FP check)
)
NEGATIVE_CONTROL_SCENARIOS = (
    "hard_brake",
    "motor_reversal",
    "wheel_slip",
    "ramp_floor",
    "loud_non_contact_sound",
)
ALL_SCENARIO_KINDS = tuple(
    dict.fromkeys((*STATIC_CONTACT_SCENARIOS, *DYNAMIC_EXPERIMENT_TEMPLATES, *NEGATIVE_CONTROL_SCENARIOS))
)


@dataclass(frozen=True)
class NoiseProfile:
    """Sensor rate, noise, quantization, and timing jitter parameters."""

    name: str
    imu_rate_hz: float = 200.0
    accel_noise_std_m_s2: float = 0.025
    gyro_noise_std_rad_s: float = 0.0025
    accel_bias_m_s2: float = 0.015
    gyro_bias_rad_s: float = 0.004
    accel_counts_per_g: float = ACCEL_SCALE_8G
    gyro_counts_per_dps: float = GYRO_SCALE_500DPS
    clock_jitter_ms: float = 0.35
    wheel_noise_std_m_s: float = 0.008
    audio_noise_std: float = 0.008
    quantize_ring: bool = True


NOISE_PROFILES: dict[str, NoiseProfile] = {
    "clean": NoiseProfile(
        "clean", imu_rate_hz=200.0, accel_noise_std_m_s2=0.0, gyro_noise_std_rad_s=0.0,
        accel_bias_m_s2=0.0, gyro_bias_rad_s=0.0, accel_counts_per_g=ACCEL_SCALE_8G,
        clock_jitter_ms=0.0, wheel_noise_std_m_s=0.0, audio_noise_std=0.001, quantize_ring=False,
    ),
    "realistic_200hz": NoiseProfile(
        "realistic_200hz", imu_rate_hz=200.0, accel_noise_std_m_s2=0.035, gyro_noise_std_rad_s=0.004,
        accel_bias_m_s2=0.02, gyro_bias_rad_s=0.006, accel_counts_per_g=ACCEL_SCALE_8G,
        clock_jitter_ms=0.35, wheel_noise_std_m_s=0.010, audio_noise_std=0.009, quantize_ring=True,
    ),
    "realistic_90hz": NoiseProfile(
        "realistic_90hz", imu_rate_hz=90.0, accel_noise_std_m_s2=0.080, gyro_noise_std_rad_s=0.012,
        accel_bias_m_s2=0.04, gyro_bias_rad_s=0.010, accel_counts_per_g=ACCEL_SCALE_8G,
        clock_jitter_ms=1.10, wheel_noise_std_m_s=0.018, audio_noise_std=0.015, quantize_ring=True,
    ),
}


@dataclass(frozen=True)
class ImpactScenario:
    """Declarative specification for one Gazebo SDF or synthetic 6D impact trial."""

    name: str
    scenario_kind: str
    speed_m_s: float = 0.35
    yaw_rate_rad_s: float = 0.0
    impact_angle_deg: float = 0.0
    contact_height_m: float = 0.025
    material: str = "wood"
    stiffness_kp: float = 1.0e5
    damping_kd: float = 120.0
    restitution: float = 0.25
    surface: str = "office"
    imu_rate_hz: float = 200.0
    contact_rate_hz: float = 200.0
    projectile_mass_kg: float = 0.12
    projectile_speed_m_s: float = 1.4


# ------------------------------------------------------------------ H0/H1: Gazebo SDF generation


def _add_surface_contact_params(collision_el: ET.Element, kp: float, kd: float, restitution: float, friction: float):
    surface = collision_el.find("surface")
    if surface is None:
        surface = gz_gen.element(collision_el, "surface")
    contact = gz_gen.element(surface, "contact")
    ode = gz_gen.element(contact, "ode")
    gz_gen.element(ode, "kp", kp)
    gz_gen.element(ode, "kd", kd)
    bounce = gz_gen.element(surface, "bounce")
    gz_gen.element(bounce, "restitution_coefficient", restitution)
    gz_gen.element(bounce, "threshold", 0.05)
    fric = surface.find("friction")
    if fric is None:
        fric = gz_gen.element(surface, "friction")
        ode_f = gz_gen.element(fric, "ode")
        gz_gen.element(ode_f, "mu", friction)
        gz_gen.element(ode_f, "mu2", friction)


def _add_impact_obstacle(world: ET.Element, scenario: ImpactScenario):
    kind = scenario.scenario_kind
    ang = math.radians(scenario.impact_angle_deg)
    if kind in ("front_collision", "front_oblique", "corner_rotation", "side_collision", "rear_collision"):
        if kind == "rear_collision":
            pose = (-0.55, 0.0, 0.12, 0.0, 0.0, ang)
            size = (0.04, 0.60, 0.24)
        elif kind == "side_collision":
            side = 1.0 if scenario.impact_angle_deg >= 0 else -1.0
            pose = (0.28, side * 0.24, 0.12, 0.0, 0.0, side * math.radians(18))
            size = (0.50, 0.04, 0.24)
        elif kind == "corner_rotation":
            pose = (0.24, 0.14, 0.12, 0.0, 0.0, math.radians(35))
            size = (0.05, 0.05, 0.24)
        else:
            pose = (0.55, 0.0, 0.12, 0.0, 0.0, ang)
            size = (0.04, 0.60, 0.24)
        model = gz_gen.element(world, "model", name=f"impact_obstacle_{kind}")
        gz_gen.element(model, "static", "true")
        gz_gen.element(model, "pose", pose)
        link = gz_gen.element(model, "link", name="obstacle_link")
        gz_gen.shape(link, "visual", gz_gen.box(size), color=(0.85, 0.35, 0.15, 1.0))
        coll = gz_gen.shape(link, "collision", gz_gen.box(size), friction=0.65)
        _add_surface_contact_params(coll, scenario.stiffness_kp, scenario.damping_kd, scenario.restitution, 0.65)
    elif kind in (
        "stationary_struck",
        "moving_struck_laterally",
        "rotating_struck_externally",
        "top_chassis_contact",
        "sustained_external_push",
        "multi_rapid_contacts",
    ):
        # Dynamic external striker / projectile body for Gazebo impact experiments
        model = gz_gen.element(world, "model", name=f"external_striker_{kind}")
        gz_gen.element(model, "static", "false")
        if kind == "top_chassis_contact":
            pose = (0.01, 0.0, 0.35, 0.0, 0.0, 0.0)
        elif kind == "moving_struck_laterally":
            pose = (0.22, 0.32, 0.055, 0.0, 0.0, 0.0)
        elif kind == "sustained_external_push":
            pose = (-0.22, 0.0, 0.055, 0.0, 0.0, 0.0)
        else:
            pose = (0.25 * math.cos(ang), 0.25 * math.sin(ang), 0.055, 0.0, 0.0, 0.0)
        gz_gen.element(model, "pose", pose)
        link = gz_gen.element(model, "link", name="striker_link")
        inertial = gz_gen.element(link, "inertial")
        gz_gen.element(inertial, "mass", scenario.projectile_mass_kg)
        r = 0.025
        i_sphere = 0.4 * scenario.projectile_mass_kg * r * r
        moments = gz_gen.element(inertial, "inertia")
        for key, val in (("ixx", i_sphere), ("iyy", i_sphere), ("izz", i_sphere),
                         ("ixy", 0.0), ("ixz", 0.0), ("iyz", 0.0)):
            gz_gen.element(moments, key, val)
        sphere = {"sphere": {"radius": r}}
        gz_gen.shape(link, "visual", sphere, color=(0.92, 0.72, 0.12, 1.0))
        coll = gz_gen.shape(link, "collision", sphere, friction=0.55)
        _add_surface_contact_params(coll, scenario.stiffness_kp, scenario.damping_kd, scenario.restitution, 0.55)
        contact = gz_gen.element(
            gz_gen.sensor(link, "striker_contact", "contact", scenario.contact_rate_hz, "contacts/striker"),
            "contact",
        )
        gz_gen.element(contact, "collision", "collision")
        gz_gen.element(contact, "topic", "/openmbot/contacts/striker")
    elif kind == "ramp_floor":
        gz_gen.stage(world, "impact_bump_strip", (0.35, 0.0, 0.005, 0.0, 0.0, 0.0),
                     (0.06, 0.40, 0.010), (0.65, 0.52, 0.25, 1.0), friction=0.80)


def build_impact_world_sdf(scenario: ImpactScenario) -> ET.ElementTree:
    """Build a Gazebo Harmonic SDF 1.10 world configured for 6D impact ground-truth logging."""
    tree = gz_gen.build(
        gains=(0.0055, 0.012, 0.00006),
        slip=None,
        drive_torque=0.145,
        brake_torque=0.115,
        slick_friction=0.11,
        limit_fixtures=True,
        surface=scenario.surface if scenario.surface in gz_gen.SURFACES else "office",
    )
    root = tree.getroot()
    world = root.find("world")
    assert world is not None
    world.set("name", f"impact_6d_{scenario.name}")

    # Align the Gazebo IMU sensor explicitly to canonical spec.IMU_XYZ and scenario rate
    robot_model = world.find('model[@name="openmbot"]')
    assert robot_model is not None
    base_link = robot_model.find('link[@name="base_link"]')
    assert base_link is not None
    imu_sensor = base_link.find('sensor[@name="imu"]')
    if imu_sensor is not None:
        pose_el = imu_sensor.find("pose")
        pose_str = " ".join(f"{v:.9g}" for v in (*spec.IMU_XYZ, 0.0, 0.0, 0.0))
        if pose_el is None:
            pose_el = ET.Element("pose")
            imu_sensor.insert(0, pose_el)
        pose_el.text = pose_str
        rate_el = imu_sensor.find("update_rate")
        if rate_el is not None:
            rate_el.text = str(scenario.imu_rate_hz)

    # Upgrade all chassis contact sensors to scenario.contact_rate_hz
    for sensor_el in base_link.findall('sensor[@type="contact"]'):
        rate_el = sensor_el.find("update_rate")
        if rate_el is not None:
            rate_el.text = str(scenario.contact_rate_hz)

    _add_impact_obstacle(world, scenario)
    ET.indent(root)
    return tree


def default_gazebo_scenarios() -> list[ImpactScenario]:
    """Return a balanced suite of static collisions, all 7 dynamic templates, and negative controls."""
    return [
        ImpactScenario("front_straight_wood", "front_collision", speed_m_s=0.38, impact_angle_deg=0.0, material="wood"),
        ImpactScenario("front_oblique_left", "front_oblique", speed_m_s=0.34, impact_angle_deg=28.0, material="drywall"),
        ImpactScenario("corner_turn_post", "corner_rotation", speed_m_s=0.28, yaw_rate_rad_s=1.8, material="metal"),
        ImpactScenario("side_glance_right", "side_collision", speed_m_s=0.30, impact_angle_deg=-22.0, material="wood"),
        ImpactScenario("rear_reverse_wall", "rear_collision", speed_m_s=-0.30, impact_angle_deg=0.0, material="drywall"),
        ImpactScenario("dyn1_stationary_struck", "stationary_struck", speed_m_s=0.0, impact_angle_deg=60.0, projectile_speed_m_s=1.6),
        ImpactScenario("dyn2_moving_struck_lat", "moving_struck_laterally", speed_m_s=0.32, impact_angle_deg=90.0, projectile_speed_m_s=1.5),
        ImpactScenario("dyn3_rotating_struck_ext", "rotating_struck_externally", speed_m_s=0.15, yaw_rate_rad_s=2.0, impact_angle_deg=-110.0),
        ImpactScenario("dyn4_top_chassis_drop", "top_chassis_contact", speed_m_s=0.10, material="plastic", projectile_speed_m_s=1.2),
        ImpactScenario("dyn5_sustained_push", "sustained_external_push", speed_m_s=0.0, material="foam", projectile_speed_m_s=0.6),
        ImpactScenario("dyn6_multi_rapid_contacts", "multi_rapid_contacts", speed_m_s=0.35, impact_angle_deg=20.0),
        ImpactScenario("dyn7_loud_non_contact", "loud_non_contact_sound", speed_m_s=0.12),
        ImpactScenario("neg_hard_brake", "hard_brake", speed_m_s=0.42),
        ImpactScenario("neg_motor_reversal", "motor_reversal", speed_m_s=0.30),
        ImpactScenario("neg_wheel_slip", "wheel_slip", speed_m_s=0.35, surface="sand"),
        ImpactScenario("neg_ramp_floor", "ramp_floor", speed_m_s=0.28),
    ]


def export_gazebo_scenarios(
    out_dir: Path,
    scenarios: Sequence[ImpactScenario] | None = None,
) -> Path:
    """Write SDF 1.10 world files and a JSON manifest for live Gazebo Harmonic runs."""
    out_dir = Path(out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    items = default_gazebo_scenarios() if scenarios is None else list(scenarios)
    manifest = {"schema_version": "openmbot.gazebo.impact_6d.manifest.v1", "scenarios": []}
    for sc in items:
        sdf_path = out_dir / f"{sc.name}.sdf"
        build_impact_world_sdf(sc).write(sdf_path, encoding="utf-8", xml_declaration=True)
        manifest["scenarios"].append({
            **asdict(sc),
            "sdf_file": sdf_path.name,
            "gz_command": f"gz sim -r -s {sdf_path.name}",
        })
    manifest_path = out_dir / "manifest.json"
    manifest_path.write_text(json.dumps(manifest, indent=2) + "\n", encoding="utf-8")
    return manifest_path


# ------------------------------------------------------------------ Gazebo live contact-log ingestion


def _quat_wxyz_to_rot(q) -> np.ndarray:
    w, x, y, z = (float(v) for v in q)
    n = math.sqrt(w * w + x * x + y * y + z * z)
    if n < 1e-12:
        return np.eye(3, dtype=np.float64)
    w, x, y, z = w / n, x / n, y / n, z / n
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
        [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
        [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)],
    ], dtype=np.float64)


def pack_ring_rows(
    t_s: np.ndarray,
    accel_imu: np.ndarray,
    gyro: np.ndarray,
    cmd_v_m_s: np.ndarray,
    cmd_w_rad_s: np.ndarray,
    wheel_v_m_s: np.ndarray,
    wheel_w_rad_s: np.ndarray,
    *,
    up: np.ndarray | None = None,
    accel_counts_per_g: float = ACCEL_SCALE_8G,
    gyro_counts_per_dps: float = GYRO_SCALE_500DPS,
    sonar_mm: np.ndarray | None = None,
) -> np.ndarray:
    """Pack sensor time-series into OpenMBot's canonical pickle-free ``ring`` dtype."""
    n = len(t_s)
    rows = np.zeros(n, dtype=ring_dtype())
    t0 = float(t_s[0])
    rows["t_us"] = np.round((t_s - t0) * 1e6).astype("<i8")

    a_counts = np.round(accel_imu * (accel_counts_per_g / GRAVITY_M_S2))
    clipped = np.any((a_counts <= -32768) | (a_counts >= 32767), axis=1)
    rows["a"] = np.clip(a_counts, -32768, 32767).astype("<i2")

    g_counts = np.round(np.rad2deg(gyro) * gyro_counts_per_dps)
    rows["g"] = np.clip(g_counts, -32768, 32767).astype("<i2")

    rows["cmd_v"] = np.clip(np.round(cmd_v_m_s * 1000.0), -32768, 32767).astype("<i2")
    rows["cmd_w"] = np.clip(np.round(cmd_w_rad_s * 1000.0), -32768, 32767).astype("<i2")
    rows["wheel_v"] = np.clip(np.round(wheel_v_m_s * 1000.0), -32768, 32767).astype("<i2")
    rows["wheel_w"] = np.clip(np.round(wheel_w_rad_s * 1000.0), -32768, 32767).astype("<i2")

    if sonar_mm is not None:
        rows["sonar_mm"] = np.clip(np.round(sonar_mm), 0, 65535).astype("<u2")
    else:
        rows["sonar_mm"] = 500
    rows["sonar_age_ms"] = 20

    if up is None:
        up_arr = np.broadcast_to(np.array([0.0, 0.0, 1.0]), (n, 3))
    else:
        up_arr = np.asarray(up, dtype=np.float64)
        norms = np.maximum(np.linalg.norm(up_arr, axis=1, keepdims=True), 1e-9)
        up_arr = up_arr / norms
    rows["up"] = np.clip(np.round(up_arr * 16384.0), -32768, 32767).astype("<i2")

    flags = np.full(n, ATTITUDE_VALID | WHEEL_FRESH, dtype=np.uint8)
    flags[clipped] |= IMU_CLIPPED
    rows["flags"] = flags
    rows["kind"] = 0
    return rows


def unpack_ring_rows(
    rows: np.ndarray,
    *,
    accel_counts_per_g: float = ACCEL_SCALE_8G,
    gyro_counts_per_dps: float = GYRO_SCALE_500DPS,
) -> dict[str, np.ndarray]:
    """Decode an OpenMBot ``ring`` structured array into SI float64 arrays."""
    t_s = rows["t_us"].astype(np.float64) * 1e-6
    accel = rows["a"].astype(np.float64) * (GRAVITY_M_S2 / accel_counts_per_g)
    gyro = np.deg2rad(rows["g"].astype(np.float64) / gyro_counts_per_dps)
    cmd_v = rows["cmd_v"].astype(np.float64) * 1e-3
    cmd_w = rows["cmd_w"].astype(np.float64) * 1e-3
    wheel_v = rows["wheel_v"].astype(np.float64) * 1e-3
    wheel_w = rows["wheel_w"].astype(np.float64) * 1e-3
    up = rows["up"].astype(np.float64) / 16384.0
    return {
        "t_s": t_s,
        "accel_imu": accel,
        "gyro": gyro,
        "cmd_v_m_s": cmd_v,
        "cmd_w_rad_s": cmd_w,
        "wheel_v_m_s": wheel_v,
        "wheel_w_rad_s": wheel_w,
        "up": up,
    }


def parse_gazebo_contact_log(
    log_path: Path,
    *,
    scenario_kind: str = "gazebo_recorded",
    impact_origin: str | None = None,
    body: MBot2RigidBody | None = None,
    accel_counts_per_g: float = ACCEL_SCALE_8G,
) -> dict[str, object]:
    """Parse a Gazebo JSONL trace (``truth``, ``imu``, ``wheels``, ``command``, ``contact_wrench``).

    Transforms world-frame Gazebo contact position, normal, force, and torque into
    the robot ``base_link`` frame using the recorded ``truth`` pose quaternion and
    labels the resulting trial strictly as ``source_backend="gazebo_contact_log"``.
    """
    body = MBot2RigidBody.stock() if body is None else body
    streams: dict[str, list[tuple[float, object]]] = {}
    with Path(log_path).open("r", encoding="utf-8") as fh:
        for line in fh:
            line = line.strip()
            if not line:
                continue
            row = json.loads(line)
            streams.setdefault(row["kind"], []).append((float(row["t"]), row["value"]))

    if len(streams.get("imu", ())) < 2 or len(streams.get("truth", ())) < 2:
        raise ValueError("Gazebo contact log requires at least 2 'imu' and 'truth' samples")

    imu_rows = sorted(streams["imu"], key=lambda item: item[0])
    truth_rows = sorted(streams["truth"], key=lambda item: item[0])
    wheel_rows = sorted(streams.get("wheels", ()), key=lambda item: item[0])
    cmd_rows = sorted(streams.get("command", ()), key=lambda item: item[0])

    t_s = np.array([t for t, _ in imu_rows], dtype=np.float64)
    accel_imu = np.array([val[0] for _, val in imu_rows], dtype=np.float64)
    gyro = np.array([val[1] for _, val in imu_rows], dtype=np.float64)

    truth_t = np.array([t for t, _ in truth_rows], dtype=np.float64)
    truth_vals = np.array([val for _, val in truth_rows], dtype=np.float64)  # x,y,z,qw,qx,qy,qz

    # Compute body-frame up vector from truth quaternion at nearest timestamp
    up = np.zeros((len(t_s), 3), dtype=np.float64)
    nearest_truth = np.clip(np.searchsorted(truth_t, t_s, side="left"), 0, len(truth_t) - 1)
    for i, idx in enumerate(nearest_truth):
        rot_wb = _quat_wxyz_to_rot(truth_vals[idx, 3:7])
        up[i] = rot_wb.T @ np.array([0.0, 0.0, 1.0])

    # Wheel velocities from Gazebo JointStatePublisher [[pos_L, vel_L], [pos_R, vel_R]]
    wheel_v = np.zeros(len(t_s), dtype=np.float64)
    wheel_w = np.zeros(len(t_s), dtype=np.float64)
    if len(wheel_rows) >= 2:
        wt = np.array([t for t, _ in wheel_rows], dtype=np.float64)
        vl = np.array([val[0][1] * spec.WHEEL_RADIUS_M for _, val in wheel_rows], dtype=np.float64)
        vr = np.array([val[1][1] * spec.WHEEL_RADIUS_M for _, val in wheel_rows], dtype=np.float64)
        wv_src = 0.5 * (vl + vr)
        ww_src = (vr - vl) / spec.WHEEL_TRACK_M
        wheel_v = np.interp(t_s, wt, wv_src)
        wheel_w = np.interp(t_s, wt, ww_src)

    cmd_v = np.zeros(len(t_s), dtype=np.float64)
    cmd_w = np.zeros(len(t_s), dtype=np.float64)
    if cmd_rows:
        ct = np.array([t for t, val in cmd_rows if val is not None], dtype=np.float64)
        cv_vals = np.array([val[0] for _, val in cmd_rows if val is not None], dtype=np.float64)
        cw_vals = np.array([val[1] for _, val in cmd_rows if val is not None], dtype=np.float64)
        if len(ct) > 0:
            idx_c = np.clip(np.searchsorted(ct, t_s, side="right") - 1, 0, len(ct) - 1)
            cmd_v = cv_vals[idx_c]
            cmd_w = cw_vals[idx_c]

    # Collect Gazebo 6D contact events (world or body frame)
    contact_events = []
    for kind_key, rows in streams.items():
        if kind_key == "contact_wrench" or kind_key.startswith("contact_6d"):
            contact_events.extend(rows)
    contact_events.sort(key=lambda item: item[0])

    is_contact = False
    contact_pt_body = None
    contact_nrm_body = None
    peak_force_body = np.zeros(3, dtype=np.float64)
    peak_torque_body = np.zeros(3, dtype=np.float64)
    impulse_lin = np.zeros(3, dtype=np.float64)
    impulse_ang = np.zeros(3, dtype=np.float64)
    impact_time_s = None

    if contact_events:
        body_forces = []
        body_torques = []
        body_pts = []
        body_nrms = []
        ctimes = []
        for ct, ev in contact_events:
            f_raw = np.asarray(ev.get("force", [0.0, 0.0, 0.0]), dtype=np.float64)
            if float(np.linalg.norm(f_raw)) < 1e-6:
                continue
            p_raw = np.asarray(ev.get("position", [0.0, 0.0, 0.0]), dtype=np.float64)
            n_raw = np.asarray(ev.get("normal", [0.0, 0.0, 0.0]), dtype=np.float64)
            frame = ev.get("frame", "world")
            if frame == "world":
                tidx = int(np.clip(np.searchsorted(truth_t, ct, side="left"), 0, len(truth_t) - 1))
                pos_w = truth_vals[tidx, :3]
                rot_wb = _quat_wxyz_to_rot(truth_vals[tidx, 3:7])
                p_b = rot_wb.T @ (p_raw - pos_w)
                f_b = rot_wb.T @ f_raw
                n_b = rot_wb.T @ n_raw
                if "torque" in ev and ev["torque"] is not None:
                    tau_b = rot_wb.T @ np.asarray(ev["torque"], dtype=np.float64)
                else:
                    tau_b = np.cross(p_b - body.com_vec, f_b)
            else:
                p_b = p_raw
                f_b = f_raw
                n_b = n_raw
                tau_b = (
                    np.asarray(ev["torque"], dtype=np.float64)
                    if ev.get("torque") is not None
                    else np.cross(p_b - body.com_vec, f_b)
                )
            ctimes.append(ct)
            body_forces.append(f_b)
            body_torques.append(tau_b)
            body_pts.append(p_b)
            body_nrms.append(n_b)

        if body_forces:
            is_contact = True
            f_arr = np.asarray(body_forces, dtype=np.float64)
            tau_arr = np.asarray(body_torques, dtype=np.float64)
            p_arr = np.asarray(body_pts, dtype=np.float64)
            n_arr = np.asarray(body_nrms, dtype=np.float64)
            ct_arr = np.asarray(ctimes, dtype=np.float64)
            mags = np.linalg.norm(f_arr, axis=1)
            pk = int(np.argmax(mags))
            peak_force_body = f_arr[pk]
            peak_torque_body = tau_arr[pk]
            weights = mags / max(float(np.sum(mags)), 1e-9)
            contact_pt_body = weights @ p_arr
            n_mean = weights @ n_arr
            n_norm = float(np.linalg.norm(n_mean))
            contact_nrm_body = (n_mean / n_norm) if n_norm > 1e-9 else None
            impact_time_s = float(ct_arr[0])
            if len(ct_arr) >= 2:
                trapz = np.trapezoid if hasattr(np, "trapezoid") else np.trapz
                impulse_lin = trapz(f_arr, ct_arr, axis=0)
                impulse_ang = trapz(tau_arr, ct_arr, axis=0)
            else:
                dt_nom = float(np.median(np.diff(t_s)))
                impulse_lin = f_arr[0] * dt_nom
                impulse_ang = tau_arr[0] * dt_nom

    ring = pack_ring_rows(
        t_s, accel_imu, gyro, cmd_v, cmd_w, wheel_v, wheel_w,
        up=up, accel_counts_per_g=accel_counts_per_g,
    )
    sector = classify_sector(contact_pt_body, contact_nrm_body) if contact_pt_body is not None else "none"
    origin = impact_origin if impact_origin is not None else ("self_induced" if is_contact else "no_contact")
    return {
        "trial_id": Path(log_path).stem,
        "source_backend": SOURCE_GAZEBO_LOG,
        "scenario_kind": scenario_kind,
        "is_contact": is_contact,
        "impact_origin": origin,
        "impact_time_s": impact_time_s,
        "impact_sector": sector,
        "contact_point_body_m": contact_pt_body.tolist() if contact_pt_body is not None else None,
        "contact_normal_body": contact_nrm_body.tolist() if contact_nrm_body is not None else None,
        "force_body_n": peak_force_body.tolist(),
        "torque_body_nm": peak_torque_body.tolist(),
        "wrench_6d": np.concatenate((peak_force_body, peak_torque_body)).tolist(),
        "impulse_6d": np.concatenate((impulse_lin, impulse_ang)).tolist(),
        "accel_counts_per_g": accel_counts_per_g,
        "ring": ring,
        "t_s": t_s,
        "accel_imu": accel_imu,
        "gyro": gyro,
        "cmd_v_m_s": cmd_v,
        "cmd_w_rad_s": cmd_w,
        "wheel_v_m_s": wheel_v,
        "wheel_w_rad_s": wheel_w,
        "up": up,
        "audio": None,
        "audio_rate_hz": 16000.0,
    }


def gazebo_log_to_contact_trace(
    log_path: Path,
    *,
    body: MBot2RigidBody | None = None,
) -> ContactTrace:
    """Convert a Gazebo JSONL contact log into the engine-agnostic :class:`ContactTrace`."""
    body = MBot2RigidBody.stock() if body is None else body
    parsed = parse_gazebo_contact_log(log_path, body=body)
    t_s = parsed["t_s"]
    omega = parsed["gyro"]
    alpha = np.gradient(omega, t_s, axis=0, edge_order=2 if len(t_s) >= 3 else 1)
    d = body.imu_lever_arm_vec
    up = parsed["up"]
    a_com = (
        parsed["accel_imu"]
        - GRAVITY_M_S2 * up
        - np.cross(alpha, d[None, :])
        - np.cross(omega, np.cross(omega, d[None, :]))
    )
    contacts = ()
    if parsed["is_contact"] and parsed["contact_point_body_m"] is not None:
        # Represent the Gazebo contact impulse along the parsed force trace
        f_trace = body.mass_kg * a_com
        nrm = parsed["contact_normal_body"] or [0.0, 0.0, 1.0]
        contacts = (
            ContactForceChannel(
                contact_point_body_m=tuple(float(v) for v in parsed["contact_point_body_m"]),
                contact_normal_body=tuple(float(v) for v in nrm),
                force_body_n=f_trace,
                material="wood",
                body_name="gazebo_chassis",
            ),
        )
    return ContactTrace(
        t_s=t_s,
        a_com_body_m_s2=a_com,
        omega_body_rad_s=omega,
        alpha_body_rad_s2=alpha,
        up_body=up,
        cmd_v_m_s=parsed["cmd_v_m_s"],
        cmd_w_rad_s=parsed["cmd_w_rad_s"],
        wheel_v_m_s=parsed["wheel_v_m_s"],
        wheel_w_rad_s=parsed["wheel_w_rad_s"],
        contacts=contacts,
        source_engine="gazebo",
    )


# ------------------------------------------------------------------ Deterministic synthetic generator


def _half_sine_pulse(t: np.ndarray, t0: float, duration_s: float) -> np.ndarray:
    u = (t - t0) / max(duration_s, 1e-6)
    return np.where((u >= 0.0) & (u <= 1.0), np.sin(math.pi * u), 0.0)


def _pick_cad_point(
    grid,
    allowed_sectors: Sequence[str],
    rng: np.random.Generator,
    *,
    require_z_min: float | None = None,
) -> tuple[np.ndarray, np.ndarray, str]:
    indices = [
        i for i, sec in enumerate(grid.sectors)
        if sec in allowed_sectors and (require_z_min is None or grid.points_m[i, 2] >= require_z_min)
    ]
    if not indices:
        indices = list(range(len(grid.points_m)))
    idx = int(indices[int(rng.integers(0, len(indices)))])
    return grid.points_m[idx].copy(), grid.normals[idx].copy(), grid.sectors[idx]


def _static_collision_impulse(
    body: MBot2RigidBody,
    contact_pt: np.ndarray,
    f_dir: np.ndarray,
    v0: float,
    w0: float,
    restitution: float,
) -> float:
    """Exact rigid-body collision impulse against a passive static obstacle.

    Uses the effective mass ``m_eff = (1/m + (r x u)^T I^{-1} (r x u))^{-1}`` so
    kinetic energy change obeys passive energy dissipation ``Delta K <= 0``.
    """
    u = f_dir / max(float(np.linalg.norm(f_dir)), 1e-9)
    r_rel = contact_pt - body.com_vec
    v_pt = np.array([v0, 0.0, 0.0], dtype=np.float64) + np.cross(np.array([0.0, 0.0, w0]), r_rel)
    v_approach = float(-np.dot(v_pt, u))
    v_approach = max(v_approach, 0.14)
    inv_I = np.linalg.inv(body.inertia_mat)
    r_cross_u = np.cross(r_rel, u)
    inv_m_eff = (1.0 / body.mass_kg) + float(r_cross_u @ inv_I @ r_cross_u)
    return float((1.0 + restitution) * v_approach / max(inv_m_eff, 1e-9))


def generate_synthetic_trial(
    scenario_kind: str,
    *,
    seed: int = 0,
    noise_profile: NoiseProfile | str = "realistic_200hz",
    body: MBot2RigidBody | None = None,
    cad_grid=None,
    duration_s: float = 0.70,
    include_audio: bool = True,
    include_slam_prior: bool = True,
) -> dict[str, object]:
    """Generate one deterministic rigid-body 6D impact or negative-control trial.

    Uses exact Newton-Euler dynamics on :meth:`MBot2RigidBody.stock` (full 3x3
    ``ASSEMBLED`` inertia tensor and ``IMU_XYZ`` lever arm). Always tagged with
    ``source_backend="rigid_body_synthetic"``.
    """
    if scenario_kind not in ALL_SCENARIO_KINDS:
        raise ValueError(f"Unknown scenario_kind {scenario_kind!r}; expected one of {ALL_SCENARIO_KINDS}")
    profile = NOISE_PROFILES[noise_profile] if isinstance(noise_profile, str) else noise_profile
    body = MBot2RigidBody.stock() if body is None else body
    grid = build_cad_surface_grid() if cad_grid is None else cad_grid
    rng = np.random.default_rng(seed)

    # High-resolution physics integration grid (2000 Hz) so forward rigid-body dynamics are exact
    dt_sim = 0.0005
    n_sim = int(round(duration_s / dt_sim)) + 1
    t_sim = np.linspace(0.0, duration_s, n_sim)
    t_event = float(rng.uniform(0.28, 0.36))

    # Material randomization
    materials = tuple(MATERIAL_ACOUSTICS.keys())
    material = str(materials[int(rng.integers(0, len(materials)))])
    if scenario_kind == "sustained_external_push":
        material = "foam"

    # Configure scenario motion & external force/torque traces
    is_contact = scenario_kind not in NEGATIVE_CONTROL_SCENARIOS
    impact_origin = "no_contact"
    expected_hypothesis = "internal_disturbance"
    expected_slam_action = "none"

    v0 = 0.0
    w0 = 0.0
    cmd_v_sim = np.zeros(n_sim, dtype=np.float64)
    cmd_w_sim = np.zeros(n_sim, dtype=np.float64)
    wheel_v_sim = np.zeros(n_sim, dtype=np.float64)
    wheel_w_sim = np.zeros(n_sim, dtype=np.float64)
    f_ext = np.zeros((n_sim, 3), dtype=np.float64)
    tau_ext = np.zeros((n_sim, 3), dtype=np.float64)
    up_sim = np.broadcast_to(np.array([0.0, 0.0, 1.0]), (n_sim, 3)).copy()

    contact_pt = None
    contact_nrm = None
    contact_sec = "none"
    non_contact_burst_s = None
    slam_obstacles = None

    if is_contact:
        # Select contact point, pre-impact twist, impulse direction, and pulse duration
        pulse_dur_s = float(rng.uniform(0.009, 0.017))
        if scenario_kind == "front_collision":
            impact_origin = "self_induced"
            expected_hypothesis = "stationary_obstacle"
            expected_slam_action = "update_static_map_and_uncertainty"
            v0 = float(rng.uniform(0.30, 0.48))
            w0 = float(rng.uniform(-0.25, 0.25))
            contact_pt, contact_nrm, contact_sec = _pick_cad_point(grid, ("front",), rng, require_z_min=-0.015)
            tang = np.array([0.0, float(rng.uniform(-0.18, 0.18)), float(rng.uniform(-0.08, 0.08))])
            f_dir = -contact_nrm + tang
            j_target = _static_collision_impulse(body, contact_pt, f_dir, v0, w0, float(rng.uniform(0.10, 0.30)))
        elif scenario_kind == "front_oblique":
            impact_origin = "self_induced"
            expected_hypothesis = "stationary_obstacle"
            expected_slam_action = "update_static_map_and_uncertainty"
            v0 = float(rng.uniform(0.32, 0.48))
            w0 = float(rng.uniform(-0.4, 0.4))
            contact_pt, contact_nrm, contact_sec = _pick_cad_point(
                grid, ("front_left", "front_right"), rng, require_z_min=-0.015
            )
            f_dir = -contact_nrm + np.array([-0.35, float(rng.uniform(-0.20, 0.20)), float(rng.uniform(-0.06, 0.06))])
            j_target = _static_collision_impulse(body, contact_pt, f_dir, v0, w0, float(rng.uniform(0.10, 0.30)))
        elif scenario_kind == "corner_rotation":
            impact_origin = "self_induced"
            expected_hypothesis = "stationary_obstacle"
            expected_slam_action = "update_static_map_and_uncertainty"
            v0 = float(rng.uniform(0.28, 0.44))
            turn_sign = 1.0 if rng.random() < 0.5 else -1.0
            w0 = turn_sign * float(rng.uniform(1.4, 2.5))
            # Pick a leading corner that is genuinely moving into the static post (v_pt . n > 0)
            candidates = []
            for i in range(len(grid.points_m)):
                if grid.sectors[i] in ("front_left", "front_right", "rear_left", "rear_right") and grid.points_m[i, 2] >= -0.015:
                    v_pt = np.array([v0, 0.0, 0.0]) + np.cross(np.array([0.0, 0.0, w0]), grid.points_m[i] - body.com_vec)
                    if float(np.dot(v_pt, grid.normals[i])) >= 0.20:
                        candidates.append(i)
            idx = int(candidates[int(rng.integers(0, len(candidates)))])
            contact_pt, contact_nrm, contact_sec = grid.points_m[idx].copy(), grid.normals[idx].copy(), grid.sectors[idx]
            v_pt = np.array([v0, 0.0, 0.0]) + np.cross(np.array([0.0, 0.0, w0]), contact_pt - body.com_vec)
            f_dir = -contact_nrm - 0.35 * (v_pt / max(float(np.linalg.norm(v_pt)), 1e-6))
            j_target = _static_collision_impulse(body, contact_pt, f_dir, v0, w0, float(rng.uniform(0.10, 0.30)))
        elif scenario_kind == "side_collision":
            impact_origin = "self_induced"
            expected_hypothesis = "stationary_obstacle"
            expected_slam_action = "update_static_map_and_uncertainty"
            v0 = float(rng.uniform(0.32, 0.46))
            side_sign = 1.0 if rng.random() < 0.5 else -1.0
            w0 = side_sign * float(rng.uniform(1.6, 2.6))
            # Pick a side point that is moving outward into the side obstacle
            candidates = []
            for i in range(len(grid.points_m)):
                if grid.sectors[i] in ("left", "right") and grid.points_m[i, 2] >= -0.015:
                    v_pt = np.array([v0, 0.0, 0.0]) + np.cross(np.array([0.0, 0.0, w0]), grid.points_m[i] - body.com_vec)
                    if float(np.dot(v_pt, grid.normals[i])) >= 0.08:
                        candidates.append(i)
            idx = int(candidates[int(rng.integers(0, len(candidates)))])
            contact_pt, contact_nrm, contact_sec = grid.points_m[idx].copy(), grid.normals[idx].copy(), grid.sectors[idx]
            v_pt = np.array([v0, 0.0, 0.0]) + np.cross(np.array([0.0, 0.0, w0]), contact_pt - body.com_vec)
            f_dir = -contact_nrm - 0.45 * (v_pt / max(float(np.linalg.norm(v_pt)), 1e-6))
            j_target = _static_collision_impulse(body, contact_pt, f_dir, v0, w0, float(rng.uniform(0.10, 0.30)))
        elif scenario_kind == "rear_collision":
            impact_origin = "self_induced"
            expected_hypothesis = "stationary_obstacle"
            expected_slam_action = "update_static_map_and_uncertainty"
            v0 = -float(rng.uniform(0.30, 0.46))
            w0 = float(rng.uniform(-0.30, 0.30))
            contact_pt, contact_nrm, contact_sec = _pick_cad_point(
                grid, ("rear", "rear_left", "rear_right"), rng, require_z_min=-0.010
            )
            f_dir = -contact_nrm + np.array([0.25, float(rng.uniform(-0.15, 0.15)), float(rng.uniform(-0.05, 0.05))])
            j_target = _static_collision_impulse(body, contact_pt, f_dir, v0, w0, float(rng.uniform(0.10, 0.30)))
        elif scenario_kind == "stationary_struck":
            impact_origin = "externally_induced"
            expected_hypothesis = "moving_external_object"
            expected_slam_action = "inflate_pose_uncertainty_only"
            v0 = 0.0
            w0 = 0.0
            contact_pt, contact_nrm, contact_sec = _pick_cad_point(
                grid, ("front", "left", "right", "rear", "front_left", "front_right", "rear_left", "rear_right"),
                rng, require_z_min=-0.010,
            )
            f_dir = -contact_nrm + rng.normal(0.0, 0.12, size=3)
            j_target = float(rng.uniform(0.11, 0.24))
        elif scenario_kind == "moving_struck_laterally":
            impact_origin = "externally_induced"
            expected_hypothesis = "moving_external_object"
            expected_slam_action = "inflate_pose_uncertainty_only"
            v0 = float(rng.uniform(0.22, 0.38))
            w0 = float(rng.uniform(-0.2, 0.2))
            # Struck on side OR retreating rear face while driving forward!
            contact_pt, contact_nrm, contact_sec = _pick_cad_point(
                grid, ("left", "right", "rear"), rng, require_z_min=-0.010
            )
            f_dir = -contact_nrm + np.array([float(rng.uniform(-0.1, 0.15)), 0.0, float(rng.uniform(-0.05, 0.05))])
            j_target = float(rng.uniform(0.12, 0.25))
        elif scenario_kind == "rotating_struck_externally":
            impact_origin = "externally_induced"
            expected_hypothesis = "moving_external_object"
            expected_slam_action = "inflate_pose_uncertainty_only"
            v0 = float(rng.uniform(0.08, 0.20))
            w0 = float(rng.choice([-1.0, 1.0])) * float(rng.uniform(1.2, 2.2))
            # Pick a retreating or non-leading face so external momentum adds kinetic energy
            candidates = []
            for i in range(len(grid.points_m)):
                if grid.sectors[i] in ("rear", "rear_left", "rear_right", "left", "right"):
                    v_pt = np.array([v0, 0.0, 0.0]) + np.cross(np.array([0.0, 0.0, w0]), grid.points_m[i])
                    if float(np.dot(v_pt, grid.normals[i])) <= 0.02:
                        candidates.append(i)
            idx = int(candidates[int(rng.integers(0, len(candidates)))]) if candidates else 0
            contact_pt, contact_nrm, contact_sec = grid.points_m[idx].copy(), grid.normals[idx].copy(), grid.sectors[idx]
            f_dir = -contact_nrm + rng.normal(0.0, 0.08, size=3)
            j_target = float(rng.uniform(0.14, 0.26))
        elif scenario_kind == "top_chassis_contact":
            impact_origin = "externally_induced"
            expected_hypothesis = "moving_external_object"
            expected_slam_action = "inflate_pose_uncertainty_only"
            v0 = float(rng.uniform(0.0, 0.22))
            w0 = float(rng.uniform(-0.4, 0.4))
            contact_pt, contact_nrm, contact_sec = _pick_cad_point(grid, ("top",), rng)
            f_dir = np.array([float(rng.uniform(-0.15, 0.15)), float(rng.uniform(-0.15, 0.15)), -1.0])
            j_target = float(rng.uniform(0.11, 0.22))
        elif scenario_kind == "sustained_external_push":
            impact_origin = "externally_induced"
            expected_hypothesis = "sustained_external_push"
            expected_slam_action = "inflate_pose_uncertainty_only"
            v0 = 0.0
            w0 = 0.0
            pulse_dur_s = float(rng.uniform(0.085, 0.140))
            contact_pt, contact_nrm, contact_sec = _pick_cad_point(
                grid, ("rear", "left", "right", "front"), rng, require_z_min=0.0
            )
            f_dir = -contact_nrm + rng.normal(0.0, 0.08, size=3)
            j_target = float(rng.uniform(0.18, 0.34))
        elif scenario_kind == "multi_rapid_contacts":
            impact_origin = "self_induced"
            expected_hypothesis = "stationary_obstacle"
            expected_slam_action = "update_static_map_and_uncertainty"
            v0 = float(rng.uniform(0.32, 0.46))
            w0 = float(rng.uniform(-0.3, 0.3))
            contact_pt, contact_nrm, contact_sec = _pick_cad_point(grid, ("front_left",), rng, require_z_min=-0.015)
            pt2, nrm2, _ = _pick_cad_point(grid, ("front_right",), rng, require_z_min=-0.015)
            f_dir = -contact_nrm + np.array([-0.3, 0.0, 0.0])
            j_target = 0.65 * _static_collision_impulse(body, contact_pt, f_dir, v0, w0, 0.15)
            # Add a second simultaneous/rapid contact 3 ms later on the opposite front corner
            f_dir2 = -nrm2 + np.array([-0.3, 0.0, 0.0])
            j_target2 = 0.50 * _static_collision_impulse(body, pt2, f_dir2, v0, w0, 0.15)
            f_dir2 /= np.linalg.norm(f_dir2)
            env2 = _half_sine_pulse(t_sim, t_event + 0.003, pulse_dur_s)
            f_peak2 = j_target2 * (math.pi / (2.0 * pulse_dur_s))
            f2 = env2[:, None] * (f_peak2 * f_dir2[None, :])
            tau2 = np.cross(pt2 - body.com_vec, f2)
            f_ext += f2
            tau_ext += tau2

        f_dir = f_dir / max(float(np.linalg.norm(f_dir)), 1e-9)
        # Half-sine integral over [0, T] is 2*T/pi -> peak force = J * pi / (2*T)
        f_peak = j_target * (math.pi / (2.0 * pulse_dur_s))
        env = _half_sine_pulse(t_sim, t_event, pulse_dur_s)
        f1 = env[:, None] * (f_peak * f_dir[None, :])
        tau1 = np.cross(contact_pt - body.com_vec, f1)
        f_ext += f1
        tau_ext += tau1

        cmd_v_sim[:] = v0
        cmd_w_sim[:] = w0
        wheel_v_sim[:] = v0
        wheel_w_sim[:] = w0
        # After contact, wheels decelerate / slip with slight lag relative to chassis shock
        post = t_sim >= t_event
        if impact_origin == "self_induced":
            decay_tau = 0.035
            wheel_v_sim[post] = v0 * np.exp(-(t_sim[post] - t_event) / decay_tau)
            wheel_w_sim[post] = w0 * np.exp(-(t_sim[post] - t_event) / decay_tau)
        else:
            # External push/strike: wheels coast with passive drag while robot gets shoved
            dv_x = float(j_target * f_dir[0] / body.mass_kg)
            wheel_v_sim[post] = v0 + 0.35 * dv_x * (1.0 - np.exp(-(t_sim[post] - t_event) / 0.04))

        # Optional noisy SLAM map obstacle cloud for A5 (present for static obstacles; absent or distant for thrown objects)
        if include_slam_prior:
            if impact_origin == "self_induced":
                # Known static obstacle near contact point (with 1-2.5 cm map uncertainty) plus a few room walls
                obs_pt = contact_pt + contact_nrm * float(rng.uniform(0.002, 0.015)) + rng.normal(0.0, 0.012, size=3)
                distractors = np.array([
                    [0.90, 0.40, 0.05],
                    [-0.85, -0.50, 0.05],
                ], dtype=np.float64)
                slam_obstacles = np.vstack((obs_pt[None, :], distractors))
            else:
                # Open room walls far away from robot (external object is NOT in the static SLAM map!)
                slam_obstacles = np.array([
                    [0.95, 0.0, 0.05],
                    [-0.95, 0.0, 0.05],
                    [0.0, 0.90, 0.05],
                    [0.0, -0.90, 0.05],
                ], dtype=np.float64)
    else:
        # Negative non-contact control scenarios
        impact_origin = "no_contact"
        expected_slam_action = "none"
        if scenario_kind == "hard_brake":
            expected_hypothesis = "internal_disturbance"
            v0 = float(rng.choice([-1.0, 1.0])) * float(rng.uniform(0.32, 0.45))
            w0 = float(rng.uniform(-0.3, 0.3))
            cmd_v_sim[:] = np.where(t_sim < t_event, v0, 0.0)
            cmd_w_sim[:] = np.where(t_sim < t_event, w0, 0.0)
            brake_dur = float(rng.uniform(0.11, 0.17))
            # Smooth traction braking deceleration (~3.5-4.7 m/s^2, matching physical brake-forward-8g)
            decel_env = _half_sine_pulse(t_sim, t_event, brake_dur)
            a_peak = abs(v0) * (math.pi / (2.0 * brake_dur))
            ax = -np.sign(v0) * a_peak * decel_env
            f_ext[:, 0] = body.mass_kg * ax
            # Ground-plane pitch coupling (observed in physical brake-reverse-8g)
            pitch_lever = body.com_m[2] + spec.WHEEL_RADIUS_M
            tau_ext[:, 1] = -0.22 * body.mass_kg * ax * pitch_lever
            wheel_v_sim = v0 + np.cumsum(ax) * dt_sim
            wheel_w_sim[:] = w0 * np.where(t_sim < t_event, 1.0, np.exp(-(t_sim - t_event) / 0.06))
        elif scenario_kind == "motor_reversal":
            expected_hypothesis = "internal_disturbance"
            v0 = float(rng.uniform(0.24, 0.36))
            w0 = float(rng.uniform(-0.8, 0.8))
            cmd_v_sim[:] = np.where(t_sim < t_event, v0, -v0)
            cmd_w_sim[:] = np.where(t_sim < t_event, w0, -w0)
            rev_dur = float(rng.uniform(0.13, 0.19))
            env = _half_sine_pulse(t_sim, t_event, rev_dur)
            ax = -(2.0 * v0 * math.pi / (2.0 * rev_dur)) * env
            aw = -(2.0 * w0 * math.pi / (2.0 * rev_dur)) * env
            f_ext[:, 0] = body.mass_kg * ax
            tau_ext[:, 2] = body.inertia_mat[2, 2] * aw
            wheel_v_sim = v0 + np.cumsum(ax) * dt_sim
            wheel_w_sim = w0 + np.cumsum(aw) * dt_sim
        elif scenario_kind == "wheel_slip":
            expected_hypothesis = "internal_disturbance"
            v0 = float(rng.uniform(0.18, 0.30))
            cmd_v_sim[:] = np.where(t_sim < t_event, v0, 0.55)
            # Wheels spin up rapidly on slick floor while body accelerates weakly
            slip_dur = 0.14
            env = _half_sine_pulse(t_sim, t_event, slip_dur)
            ax_body = 1.1 * env
            f_ext[:, 0] = body.mass_kg * ax_body
            wheel_v_sim = np.where(
                t_sim < t_event,
                v0,
                v0 + (0.55 - v0) * (1.0 - np.exp(-(t_sim - t_event) / 0.04)),
            )
        elif scenario_kind == "ramp_floor":
            expected_hypothesis = "ground_disturbance"
            v0 = float(rng.uniform(0.22, 0.35))
            cmd_v_sim[:] = v0
            wheel_v_sim[:] = v0
            bump_dur = float(rng.uniform(0.030, 0.055))
            env = _half_sine_pulse(t_sim, t_event, bump_dur)
            # Predominantly upward vertical normal force (+Z) + mild nose-up pitch
            f_ext[:, 2] = body.mass_kg * float(rng.uniform(4.5, 8.5)) * env
            f_ext[:, 0] = -body.mass_kg * float(rng.uniform(0.6, 1.4)) * env
            tau_ext[:, 1] = -0.025 * env
            pitch = 0.08 * np.where(t_sim >= t_event, 1.0 - np.exp(-(t_sim - t_event) / 0.05), 0.0)
            up_sim[:, 0] = -np.sin(pitch)
            up_sim[:, 2] = np.cos(pitch)
        elif scenario_kind == "loud_non_contact_sound":
            expected_hypothesis = "unknown"
            v0 = float(rng.uniform(0.0, 0.20))
            cmd_v_sim[:] = v0
            wheel_v_sim[:] = v0
            non_contact_burst_s = t_event

    # Forward exact Newton-Euler integration in body frame
    inertia = body.inertia_mat
    inv_I = np.linalg.inv(inertia)
    d = body.imu_lever_arm_vec

    omega_sim = np.zeros((n_sim, 3), dtype=np.float64)
    alpha_sim = np.zeros((n_sim, 3), dtype=np.float64)
    a_com_sim = np.zeros((n_sim, 3), dtype=np.float64)
    a_imu_sim = np.zeros((n_sim, 3), dtype=np.float64)
    omega_sim[0, 2] = w0

    for k in range(n_sim):
        om = omega_sim[k]
        a_com_sim[k] = f_ext[k] / body.mass_kg
        alpha_sim[k] = inv_I @ (tau_ext[k] - np.cross(om, inertia @ om))
        # Exact IMU specific force at IMU_XYZ including lever-arm tangential + centripetal terms
        a_imu_sim[k] = (
            a_com_sim[k]
            + GRAVITY_M_S2 * up_sim[k]
            + np.cross(alpha_sim[k], d)
            + np.cross(om, np.cross(om, d))
        )
        if k + 1 < n_sim:
            omega_sim[k + 1] = om + alpha_sim[k] * dt_sim

    # Sample at IMU rate with optional clock jitter
    dt_imu = 1.0 / profile.imu_rate_hz
    t_nom = np.arange(0.0, duration_s + 1e-9, dt_imu)
    if profile.clock_jitter_ms > 0.0 and len(t_nom) > 2:
        jitter = rng.normal(0.0, profile.clock_jitter_ms * 1e-3, size=len(t_nom))
        jitter[0] = 0.0
        jitter[-1] = 0.0
        t_samp = np.clip(t_nom + jitter, 0.0, duration_s)
        # Ensure strictly increasing timestamps
        for i in range(1, len(t_samp)):
            if t_samp[i] <= t_samp[i - 1] + 5e-4:
                t_samp[i] = min(duration_s, t_samp[i - 1] + 5e-4)
    else:
        t_samp = t_nom

    def _interp3(arr):
        return np.column_stack([np.interp(t_samp, t_sim, arr[:, ax]) for ax in range(3)])

    a_imu_samp = _interp3(a_imu_sim)
    gyro_samp = _interp3(omega_sim)
    up_samp = _interp3(up_sim)
    cmd_v_samp = np.interp(t_samp, t_sim, cmd_v_sim)
    cmd_w_samp = np.interp(t_samp, t_sim, cmd_w_sim)
    wheel_v_samp = np.interp(t_samp, t_sim, wheel_v_sim)
    wheel_w_samp = np.interp(t_samp, t_sim, wheel_w_sim)

    # Add IMU noise, constant bias, and wheel noise
    if profile.accel_noise_std_m_s2 > 0.0:
        a_imu_samp += rng.normal(0.0, profile.accel_noise_std_m_s2, size=a_imu_samp.shape)
    if profile.accel_bias_m_s2 > 0.0:
        a_imu_samp += rng.normal(0.0, profile.accel_bias_m_s2, size=(1, 3))
    if profile.gyro_noise_std_rad_s > 0.0:
        gyro_samp += rng.normal(0.0, profile.gyro_noise_std_rad_s, size=gyro_samp.shape)
    if profile.gyro_bias_rad_s > 0.0:
        gyro_samp += rng.normal(0.0, profile.gyro_bias_rad_s, size=(1, 3))
    if profile.wheel_noise_std_m_s > 0.0:
        wheel_v_samp += rng.normal(0.0, profile.wheel_noise_std_m_s, size=wheel_v_samp.shape)
        wheel_w_samp += rng.normal(0.0, profile.wheel_noise_std_m_s / spec.HALF_TRACK_M, size=wheel_w_samp.shape)

    ring = pack_ring_rows(
        t_samp, a_imu_samp, gyro_samp, cmd_v_samp, cmd_w_samp, wheel_v_samp, wheel_w_samp,
        up=up_samp, accel_counts_per_g=profile.accel_counts_per_g,
        gyro_counts_per_dps=profile.gyro_counts_per_dps,
    )
    if profile.quantize_ring:
        decoded = unpack_ring_rows(
            ring,
            accel_counts_per_g=profile.accel_counts_per_g,
            gyro_counts_per_dps=profile.gyro_counts_per_dps,
        )
        t_out = decoded["t_s"]
        a_out = decoded["accel_imu"]
        g_out = decoded["gyro"]
        cv_out = decoded["cmd_v_m_s"]
        cw_out = decoded["cmd_w_rad_s"]
        wv_out = decoded["wheel_v_m_s"]
        ww_out = decoded["wheel_w_rad_s"]
        up_out = decoded["up"]
    else:
        t_out = t_samp - t_samp[0]
        a_out, g_out = a_imu_samp, gyro_samp
        cv_out, cw_out = cmd_v_samp, cmd_w_samp
        wv_out, ww_out = wheel_v_samp, wheel_w_samp
        up_out = up_samp

    # Ground-truth peak wrench & integrated 6D impulse from exact high-res sim
    trapz = np.trapezoid if hasattr(np, "trapezoid") else np.trapz
    if is_contact:
        # Integrate over exact contact pulse span (or full impact window for sustained push)
        mask_gt = (t_sim >= t_event - 0.001) & (t_sim <= t_event + 0.025)
        if scenario_kind == "sustained_external_push":
            # Compare against impulse delivered over default 20 ms impact window
            mask_gt = (t_sim >= t_event) & (t_sim <= t_event + 0.020)
        gt_lin_imp = trapz(f_ext[mask_gt], t_sim[mask_gt], axis=0)
        gt_ang_imp = trapz(tau_ext[mask_gt], t_sim[mask_gt], axis=0)
        pk_idx = int(np.argmax(np.linalg.norm(f_ext, axis=1)))
        gt_peak_f = f_ext[pk_idx]
        gt_peak_tau = tau_ext[pk_idx]
    else:
        gt_lin_imp = np.zeros(3, dtype=np.float64)
        gt_ang_imp = np.zeros(3, dtype=np.float64)
        gt_peak_f = np.zeros(3, dtype=np.float64)
        gt_peak_tau = np.zeros(3, dtype=np.float64)

    # H3 Level 1 acoustic waveform
    audio = None
    audio_fs = 16000.0
    if include_audio:
        ac_cfg = AcousticChannelConfig(sample_rate_hz=audio_fs, base_noise_std=profile.audio_noise_std)
        f_mag_sim = np.linalg.norm(f_ext, axis=1) if is_contact else np.zeros(n_sim, dtype=np.float64)
        audio = simulate_acoustic_level1(
            t_sim,
            f_mag_sim,
            contact_pt,
            wheel_v_m_s=wheel_v_sim,
            material=material,
            body=body,
            config=ac_cfg,
            non_contact_burst_s=non_contact_burst_s,
            rng=rng,
        )

    return {
        "trial_id": f"{scenario_kind}_s{seed}_{profile.name}",
        "source_backend": SOURCE_RIGID_SYNTHETIC,
        "noise_profile": profile.name,
        "scenario_kind": scenario_kind,
        "material": material,
        "is_contact": is_contact,
        "impact_origin": impact_origin,
        "expected_hypothesis": expected_hypothesis,
        "expected_slam_action": expected_slam_action,
        "impact_time_s": float(t_event) if is_contact else None,
        "impact_sector": contact_sec,
        "contact_point_body_m": contact_pt.tolist() if contact_pt is not None else None,
        "contact_normal_body": contact_nrm.tolist() if contact_nrm is not None else None,
        "force_body_n": gt_peak_f.tolist(),
        "torque_body_nm": gt_peak_tau.tolist(),
        "wrench_6d": np.concatenate((gt_peak_f, gt_peak_tau)).tolist(),
        "impulse_6d": np.concatenate((gt_lin_imp, gt_ang_imp)).tolist(),
        "accel_counts_per_g": profile.accel_counts_per_g,
        "ring": ring,
        "t_s": t_out,
        "accel_imu": a_out,
        "gyro": g_out,
        "cmd_v_m_s": cv_out,
        "cmd_w_rad_s": cw_out,
        "wheel_v_m_s": wv_out,
        "wheel_w_rad_s": ww_out,
        "up": up_out,
        "audio": audio,
        "audio_rate_hz": audio_fs,
        "slam_obstacles_body": slam_obstacles,
    }


def generate_benchmark_dataset(
    *,
    trials_per_kind: int = 4,
    seed: int = 127,
    noise_profile: NoiseProfile | str = "realistic_200hz",
    scenario_kinds: Sequence[str] = ALL_SCENARIO_KINDS,
    include_audio: bool = True,
) -> list[dict[str, object]]:
    """Generate a balanced deterministic dataset covering positive + negative scenarios."""
    body = MBot2RigidBody.stock()
    cad_grid = build_cad_surface_grid()
    dataset = []
    idx = 0
    for kind in scenario_kinds:
        for rep in range(trials_per_kind):
            dataset.append(
                generate_synthetic_trial(
                    kind,
                    seed=seed + idx * 31 + rep,
                    noise_profile=noise_profile,
                    body=body,
                    cad_grid=cad_grid,
                    include_audio=include_audio,
                )
            )
            idx += 1
    return dataset


# ------------------------------------------------------------------ Pickle-free NPZ + JSON persistence


def save_trial_npz(trial: Mapping[str, object], out_path: Path) -> tuple[Path, Path]:
    """Save a labelled trial as pickle-free ``.npz`` (with ``ring``) + ``.json`` metadata."""
    out_path = Path(out_path)
    out_path.parent.mkdir(parents=True, exist_ok=True)
    npz_path = out_path.with_suffix(".npz")
    json_path = out_path.with_suffix(".json")

    arrays = {
        "ring": np.asarray(trial["ring"], dtype=ring_dtype()),
        "wrench_6d": np.asarray(trial["wrench_6d"], dtype=np.float64),
        "impulse_6d": np.asarray(trial["impulse_6d"], dtype=np.float64),
    }
    if trial.get("audio") is not None:
        arrays["audio"] = np.asarray(trial["audio"], dtype=np.float32)
    if trial.get("slam_obstacles_body") is not None:
        arrays["slam_obstacles_body"] = np.asarray(trial["slam_obstacles_body"], dtype=np.float64)
    np.savez_compressed(npz_path, **arrays)

    meta = {
        "schema_version": "openmbot.impact_6d.trial.v1",
        "trial_id": trial["trial_id"],
        "source_backend": trial["source_backend"],
        "noise_profile": trial.get("noise_profile"),
        "scenario_kind": trial["scenario_kind"],
        "material": trial.get("material"),
        "is_contact": bool(trial["is_contact"]),
        "impact_origin": trial["impact_origin"],
        "expected_hypothesis": trial.get("expected_hypothesis"),
        "expected_slam_action": trial.get("expected_slam_action"),
        "impact_time_s": trial["impact_time_s"],
        "impact_sector": trial["impact_sector"],
        "contact_point_body_m": trial["contact_point_body_m"],
        "contact_normal_body": trial["contact_normal_body"],
        "force_body_n": trial["force_body_n"],
        "torque_body_nm": trial["torque_body_nm"],
        "wrench_6d": trial["wrench_6d"],
        "impulse_6d": trial["impulse_6d"],
        "accel_counts_per_g": float(trial.get("accel_counts_per_g", ACCEL_SCALE_8G)),
        "audio_rate_hz": float(trial.get("audio_rate_hz", 16000.0)),
    }
    json_path.write_text(json.dumps(meta, indent=2) + "\n", encoding="utf-8")
    return npz_path, json_path


def load_trial_npz(path: Path) -> dict[str, object]:
    """Load a labelled trial strictly with ``allow_pickle=False``."""
    path = Path(path)
    npz_path = path.with_suffix(".npz")
    json_path = path.with_suffix(".json")
    meta = json.loads(json_path.read_text(encoding="utf-8"))
    with np.load(npz_path, allow_pickle=False) as data:
        ring = data["ring"].copy()
        audio = data["audio"].copy() if "audio" in data.files else None
        slam_obs = data["slam_obstacles_body"].copy() if "slam_obstacles_body" in data.files else None
    scale = float(meta.get("accel_counts_per_g", ACCEL_SCALE_8G))
    decoded = unpack_ring_rows(ring, accel_counts_per_g=scale)
    return {
        **meta,
        "ring": ring,
        **decoded,
        "audio": audio,
        "slam_obstacles_body": slam_obs,
    }


def evaluate_noise_sensitivity(
    *,
    trials_per_kind: int = 3,
    seed: int = 127,
    mode: str = "A4",
    profiles: Sequence[str] = ("clean", "realistic_200hz", "realistic_90hz"),
    windows: WindowConfig = WindowConfig(),
) -> dict[str, object]:
    """Compare reconstruction metrics across clean, 200 Hz, and 90 Hz noise profiles."""
    out = {}
    for prof in profiles:
        ds = generate_benchmark_dataset(trials_per_kind=trials_per_kind, seed=seed, noise_profile=prof)
        rep = evaluate_ablation_suite(ds, modes=(mode,), windows=windows)
        out[prof] = rep["modes"][mode]
    return {
        "schema_version": "openmbot.impact_6d.noise_ablation.v1",
        "mode": mode,
        "profiles": out,
    }


# ------------------------------------------------------------------ CLI


def main(argv: Sequence[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    sub = parser.add_subparsers(dest="cmd", required=True)

    p_sdf = sub.add_parser("export-sdf", help="Export Gazebo Harmonic SDF 1.10 6D impact scenarios")
    p_sdf.add_argument("--out-dir", type=Path, required=True)

    p_gen = sub.add_parser("generate-dataset", help="Generate labelled pickle-free NPZ+JSON synthetic dataset")
    p_gen.add_argument("--out-dir", type=Path, required=True)
    p_gen.add_argument("--trials-per-kind", type=int, default=3)
    p_gen.add_argument("--seed", type=int, default=127)
    p_gen.add_argument("--noise-profile", choices=tuple(NOISE_PROFILES), default="realistic_200hz")

    p_gz = sub.add_parser("ingest-gazebo", help="Convert a live Gazebo JSONL contact+IMU log to NPZ+JSON")
    p_gz.add_argument("log", type=Path)
    p_gz.add_argument("--out", type=Path, required=True)
    p_gz.add_argument("--scenario-kind", default="gazebo_recorded")

    p_eval = sub.add_parser("evaluate", help="Run H5 A0-A5 sensor ablation and noise-sensitivity benchmarks")
    p_eval.add_argument("--trials-per-kind", type=int, default=4)
    p_eval.add_argument("--seed", type=int, default=127)
    p_eval.add_argument("--noise-profile", choices=tuple(NOISE_PROFILES), default="realistic_200hz")
    p_eval.add_argument("--pre-window-ms", type=float, default=200.0)
    p_eval.add_argument("--impact-window-ms", type=float, default=20.0)
    p_eval.add_argument("--post-window-ms", type=float, default=100.0)
    p_eval.add_argument("--with-noise-ablation", action="store_true")
    p_eval.add_argument("--out", type=Path, help="Optional JSON path to save report")

    p_inv = sub.add_parser("inventory-evidence", help="H0 inventory of saved physical recordings in docs/evidence/2026-12-16")
    p_inv.add_argument("--evidence-dir", type=Path, default=DEFAULT_EVIDENCE_DIR)
    p_inv.add_argument("--out", type=Path, help="Optional JSON path to save inventory")

    p_cmp = sub.add_parser(
        "compare-models",
        help="Compare C0-C3 (classical), L1-L2 (learned FP32), and H0 (hybrid) on disjoint train/test splits",
    )
    p_cmp.add_argument("--train-per-kind", type=int, default=6)
    p_cmp.add_argument("--test-per-kind", type=int, default=4)
    p_cmp.add_argument("--seed", type=int, default=127)
    p_cmp.add_argument("--noise-profile", choices=tuple(NOISE_PROFILES), default="realistic_200hz")
    p_cmp.add_argument("--use-slam-prior", action="store_true")
    p_cmp.add_argument("--out", type=Path, help="Optional JSON path to save comparison report")

    args = parser.parse_args(argv)
    if args.cmd == "compare-models":
        train_ds = generate_benchmark_dataset(
            trials_per_kind=args.train_per_kind, seed=args.seed, noise_profile=args.noise_profile
        )
        test_ds = generate_benchmark_dataset(
            trials_per_kind=args.test_per_kind, seed=args.seed + 10_000, noise_profile=args.noise_profile
        )
        report = compare_three_estimator_families(train_ds, test_ds, use_slam_prior=args.use_slam_prior)
        text = json.dumps(report, indent=2)
        if args.out is not None:
            args.out.parent.mkdir(parents=True, exist_ok=True)
            args.out.write_text(text + "\n", encoding="utf-8")
        print(text)
        return 0
    if args.cmd == "inventory-evidence":
        inv = inventory_physical_recordings(args.evidence_dir)
        text = json.dumps(inv, indent=2)
        if args.out is not None:
            args.out.parent.mkdir(parents=True, exist_ok=True)
            args.out.write_text(text + "\n", encoding="utf-8")
        print(text)
        return 0
    if args.cmd == "export-sdf":
        manifest = export_gazebo_scenarios(args.out_dir)
        print(json.dumps({"manifest": str(manifest)}, indent=2))
        return 0
    if args.cmd == "generate-dataset":
        ds = generate_benchmark_dataset(
            trials_per_kind=args.trials_per_kind,
            seed=args.seed,
            noise_profile=args.noise_profile,
        )
        index = []
        for tr in ds:
            npz_p, json_p = save_trial_npz(tr, args.out_dir / tr["trial_id"])
            index.append({"trial_id": tr["trial_id"], "npz": npz_p.name, "json": json_p.name,
                          "source_backend": tr["source_backend"], "scenario_kind": tr["scenario_kind"],
                          "is_contact": tr["is_contact"]})
        (args.out_dir / "dataset_index.json").write_text(json.dumps(index, indent=2) + "\n", encoding="utf-8")
        print(json.dumps({"count": len(index), "out_dir": str(args.out_dir)}, indent=2))
        return 0
    if args.cmd == "ingest-gazebo":
        trial = parse_gazebo_contact_log(args.log, scenario_kind=args.scenario_kind)
        npz_p, json_p = save_trial_npz(trial, args.out)
        print(json.dumps({"npz": str(npz_p), "json": str(json_p), "source_backend": trial["source_backend"]}, indent=2))
        return 0
    if args.cmd == "evaluate":
        windows = WindowConfig(args.pre_window_ms, args.impact_window_ms, args.post_window_ms)
        ds = generate_benchmark_dataset(
            trials_per_kind=args.trials_per_kind,
            seed=args.seed,
            noise_profile=args.noise_profile,
        )
        report = evaluate_ablation_suite(ds, modes=ABLATION_MODES, windows=windows)
        if args.with_noise_ablation:
            report["noise_sensitivity"] = evaluate_noise_sensitivity(
                trials_per_kind=max(2, args.trials_per_kind // 2),
                seed=args.seed,
                windows=windows,
            )
        text = json.dumps(report, indent=2)
        if args.out is not None:
            args.out.parent.mkdir(parents=True, exist_ok=True)
            args.out.write_text(text + "\n", encoding="utf-8")
        print(text)
        return 0
    return 2


if __name__ == "__main__":
    raise SystemExit(main())
