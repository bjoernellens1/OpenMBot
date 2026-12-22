"""Unit and MuJoCo/Gazebo verification tests for the Ø25.0 mm POM ball roller caster physics model."""
from __future__ import annotations

import math
import xml.etree.ElementTree as ET

import numpy as np
import pytest

from openmbot.model.ball_caster_physics import (
    BALL_CASTER_BALL_INERTIA_KG_M2,
    BALL_CASTER_BALL_MASS_KG,
    BALL_CASTER_CENTER_M,
    BALL_CASTER_HOUSING_COMPONENT,
    BALL_CASTER_RADIUS_M,
    FACET_UNIT_VECTORS,
    HOUSING_COLLISION_BOXES,
    STOCK_ROLLER_WIDTH_M,
    BallCasterPhysicsParams,
    ball_caster_assembled,
    ball_caster_links,
    cup_friction_torque,
    normalize_caster_profile,
    rolling_regime_analysis,
    solve_facet_loads,
)
from openmbot.model.mass_properties import ASSEMBLED, COMPONENTS


def test_ball_caster_links_and_mass_conservation():
    """Verify exact STL-derived PETG clamshell + M3 hardware + POM sphere mass & positive-definite inertia."""
    links = ball_caster_links()
    asm = ball_caster_assembled()

    removed_kg = COMPONENTS["cad_caster_roller"].mass_kg + COMPONENTS["caster_mount"].mass_kg
    added_kg = BALL_CASTER_HOUSING_COMPONENT.mass_kg + BALL_CASTER_BALL_MASS_KG
    assert asm.mass_kg == pytest.approx(ASSEMBLED.mass_kg - removed_kg + added_kg, abs=1e-9)
    # Net mass delta is ~+19.74 g (+0.01974 kg)
    assert 0.018 <= asm.mass_kg - ASSEMBLED.mass_kg <= 0.022
    assert links["caster_link"].mass_kg == pytest.approx(BALL_CASTER_BALL_MASS_KG, abs=1e-9)
    assert links["caster_link"].tensor_kg_m2[:3] == pytest.approx((BALL_CASTER_BALL_INERTIA_KG_M2,) * 3, rel=1e-9)

    for name, props in links.items():
        ixx, iyy, izz, ixy, ixz, iyz = props.tensor_kg_m2
        mat = np.array([[ixx, ixy, ixz], [ixy, iyy, iyz], [ixz, iyz, izz]], dtype=np.float64)
        eigs = np.linalg.eigvalsh(mat)
        assert np.all(eigs > 0.0), f"{name} inertia tensor is not positive definite: {eigs}"


def test_facet_unit_vectors_and_unilateral_load_solver():
    """Verify 4 oblique PETG bearing facets solve vertical, tilted, unilateral, and inverted loads exactly."""
    norms = np.linalg.norm(FACET_UNIT_VECTORS, axis=1)
    assert np.allclose(norms, 1.0, atol=1e-12)

    # 1. Pure vertical load: symmetric sharing with exact wedge amplification 1 / uz = 1.2524
    loads, lip = solve_facet_loads(np.array([0.0, 0.0, 2.5]))
    assert lip == 0.0
    assert np.allclose(loads, loads[0], atol=1e-12)
    assert np.allclose(FACET_UNIT_VECTORS.T @ loads, [0.0, 0.0, 2.5], atol=1e-12)
    assert float(np.sum(loads) / 2.5) == pytest.approx(1.0 / FACET_UNIT_VECTORS[0, 2], rel=1e-6)

    # 2. Tilted load right on the boundary of the 4-facet positive cone (Fy / Fz = uy / uz):
    #    two opposite facets unload to 0 while the two loaded facets satisfy exact 3D equilibrium!
    uy, uz = float(FACET_UNIT_VECTORS[0, 1]), float(FACET_UNIT_VECTORS[0, 2])
    f_cone = np.array([0.0, uy / uz, 1.0])
    loads_cone, lip_cone = solve_facet_loads(f_cone)
    assert lip_cone == 0.0
    assert np.all(loads_cone >= 0.0)
    assert np.sum(loads_cone <= 1e-12) == 2
    assert np.allclose(FACET_UNIT_VECTORS.T @ loads_cone, f_cone, atol=1e-9)

    # 3. Extreme lateral load outside the cone: active-set NNLS still unloads negative facets cleanly
    loads_lat, lip_lat = solve_facet_loads(np.array([0.0, 2.0, 1.0]))
    assert lip_lat == 0.0 and np.all(loads_lat >= 0.0) and np.sum(loads_lat == 0.0) == 2

    # 3. Inverted load (F_z < 0): upper facets unload cleanly, lower capture lips hold the ball
    loads_inv, lip_inv = solve_facet_loads(np.array([0.0, 0.0, -0.5]))
    assert np.all(loads_inv == 0.0)
    assert lip_inv == pytest.approx(0.5, abs=1e-12)


def test_cup_friction_strict_passivity_and_exact_wedge_ratios():
    """Verify strict energy passivity (omega . tau <= 0) and exact directional effective rolling friction."""
    p = BallCasterPhysicsParams.preset("dry_petg_pom")
    rng = np.random.default_rng(42)

    for _ in range(100):
        w = rng.normal(0.0, 15.0, size=3)
        f = rng.normal(0.0, 2.0, size=3)
        f[2] += 1.5
        tau, info = cup_friction_torque(w, f, p)
        assert float(np.dot(w, tau)) <= 1e-12
        assert info["dissipated_power_w"] >= -1e-12

    # Unloaded / airborne ball must have near-zero torque (only tiny viscous stabilizer)
    tau_air, info_air = cup_friction_torque(np.array([0.0, 10.0, 0.0]), np.zeros(3), p)
    assert float(np.linalg.norm(tau_air)) < 5e-4
    assert info_air["effective_rolling_mu"] == 0.0

    # Realistic rolling speed (20 rad/s = 0.25 m/s) converges cleanly to exact analytical effective rolling mu
    fz = 2.5
    tau_fwd, _ = cup_friction_torque(np.array([0.0, 20.0, 0.0]), np.array([0.0, 0.0, fz]), p)
    assert abs(tau_fwd[1]) / (p.radius_m * fz) == pytest.approx(p.effective_rolling_mu_forward, rel=1.5e-2)
    assert p.effective_rolling_mu_forward == pytest.approx(2.0 / math.sqrt(3.0) * p.cup_mu, rel=1e-5)

    tau_lat, _ = cup_friction_torque(np.array([20.0, 0.0, 0.0]), np.array([0.0, 0.0, fz]), p)
    assert abs(tau_lat[0]) / (p.radius_m * fz) == pytest.approx(p.effective_rolling_mu_lateral, rel=1.5e-2)

    tau_spin, _ = cup_friction_torque(np.array([0.0, 0.0, 20.0]), np.array([0.0, 0.0, fz]), p)
    assert abs(tau_spin[2]) / (p.radius_m * fz) == pytest.approx(p.effective_spin_mu_vertical, rel=2.5e-2)


def test_rolling_regime_transition_and_yaw_advantage():
    """Verify dry PETG rolls on PVC gym ball (~4x lower yaw torque) but slides on mu=0.18 floor; PTFE rolls on both."""
    dry = BallCasterPhysicsParams.preset("dry_petg_pom")
    ptfe = BallCasterPhysicsParams.preset("ptfe_lubed")

    pvc_dry = rolling_regime_analysis(0.80, dry)
    pvc_ptfe = rolling_regime_analysis(0.80, ptfe)
    assert pvc_dry["rolls_forward"] is True and pvc_dry["rolls_lateral"] is True
    assert pvc_dry["yaw_torque_reduction_x"] >= 3.5
    assert pvc_ptfe["yaw_torque_reduction_x"] >= 6.5

    slick_dry = rolling_regime_analysis(0.18, dry)
    slick_ptfe = rolling_regime_analysis(0.18, ptfe)
    assert slick_dry["rolls_forward"] is False and slick_dry["rolls_lateral"] is False
    assert slick_ptfe["rolls_forward"] is True and slick_ptfe["rolls_lateral"] is True


def test_gazebo_sdf_and_crown_pose_pom25_ball():
    """Verify Gazebo SDF generator and analytical crown pose support caster_profile='pom25_ball' cleanly."""
    sim2sim = pytest.importorskip("sim.gazebo.ball_sim2sim")
    gz_gen = pytest.importorskip("sim.gazebo.generate")
    compute_ball_crown_pose = sim2sim.compute_ball_crown_pose
    gz_robot = gz_gen.robot

    world = ET.Element("world", name="test")
    gz_robot(world, (0.45, 0.25, 0.015), 0.045, 0.145, 0.055, False, 0.0001, caster_profile="pom25_ball")
    caster = world.find(".//link[@name='caster_link']")
    assert caster is not None
    pose_vals = [float(x) for x in caster.findtext("pose").split()]
    assert pose_vals[0] == pytest.approx(BALL_CASTER_CENTER_M[0], abs=1e-6)
    assert pose_vals[2] == pytest.approx(BALL_CASTER_CENTER_M[2], abs=1e-6)
    radius_txt = caster.findtext(".//collision[@name='ball']//radius")
    assert float(radius_txt) == pytest.approx(BALL_CASTER_RADIUS_M, abs=1e-6)
    for h_name, _, _ in HOUSING_COLLISION_BOXES:
        assert world.find(f".//collision[@name='{h_name}']") is not None

    # Crown pose on Ø600 mm gym ball must be distinct from stock and strictly tangent to sphere
    crown_stock = compute_ball_crown_pose(ball_radius=0.30, caster_profile="stock")
    crown_pom = compute_ball_crown_pose(ball_radius=0.30, caster_profile="pom25_ball")
    assert crown_pom["sdf_pitch_y_rad"] != pytest.approx(crown_stock["sdf_pitch_y_rad"], abs=1e-3)
    cx, _, cz = crown_pom["sphere_in_axle"]
    dist_caster = math.hypot(BALL_CASTER_CENTER_M[0] - cx, BALL_CASTER_CENTER_M[2] - cz)
    assert dist_caster == pytest.approx(0.30 + BALL_CASTER_RADIUS_M, abs=1e-5)

    # STEP Solid 27 crowned/tapered stock_axle tread mesh + preserved stock_cylinder in Gazebo SDF
    world_ax = ET.Element("world", name="test_axle")
    gz_robot(world_ax, (0.45, 0.25, 0.015), 0.045, 0.145, 0.055, False, 0.0001, caster_profile="stock_axle")
    jnt_ax = world_ax.find(".//joint[@name='caster_joint']")
    assert jnt_ax is not None and jnt_ax.get("type") == "revolute"
    mesh_uri = world_ax.findtext(".//link[@name='caster_link']//collision[@name='ball']//mesh/uri")
    assert mesh_uri is not None and mesh_uri.endswith("stock_caster_roller.stl")

    world_cyl = ET.Element("world", name="test_cyl")
    gz_robot(world_cyl, (0.45, 0.25, 0.015), 0.045, 0.145, 0.055, False, 0.0001, caster_profile="stock_cylinder")
    cyl_len = world_cyl.findtext(".//link[@name='caster_link']//collision[@name='ball']//cylinder/length")
    assert float(cyl_len) == pytest.approx(STOCK_ROLLER_WIDTH_M, abs=1e-6)
    assert normalize_caster_profile("stock") == "legacy_ball"
    assert normalize_caster_profile("stock_fixed_roller") == "stock_axle"
    assert normalize_caster_profile("stock_cylinder") == "stock_cylinder"
    assert normalize_caster_profile("pom25") == "pom25_ball"


def test_step_stock_roller_contour_and_lean_reach():
    """Verify STEP Solid 27 roller contour dimensions and exact 10 deg lean reach (8.19 mm vs 9.92 mm cylinder)."""
    from openmbot.model.ball_caster_physics import (
        STOCK_ROLLER_CROWN_WIDTH_M,
        STOCK_ROLLER_END_RADIUS_M,
        STOCK_ROLLER_RADIUS_M,
        stock_roller_contour_points,
        stock_roller_lean_reach_m,
        stock_roller_stl_bytes,
    )

    pts = stock_roller_contour_points(fillet_steps=8)
    ys = [p[0] for p in pts]
    rs = [p[1] for p in pts]
    assert min(ys) == pytest.approx(-0.5 * STOCK_ROLLER_WIDTH_M, abs=1e-9)
    assert max(ys) == pytest.approx(0.5 * STOCK_ROLLER_WIDTH_M, abs=1e-9)
    assert max(rs) == pytest.approx(STOCK_ROLLER_RADIUS_M, abs=1e-9)
    assert pts[0][1] == pytest.approx(STOCK_ROLLER_END_RADIUS_M, abs=1e-9)
    assert pts[-1][1] == pytest.approx(STOCK_ROLLER_END_RADIUS_M, abs=1e-9)
    # Central flat crown spans +-1.655 mm at R = 8.00 mm
    crown_ys = [abs(y) for y, r in pts if abs(r - STOCK_ROLLER_RADIUS_M) < 1e-9]
    assert max(crown_ys) == pytest.approx(0.5 * STOCK_ROLLER_CROWN_WIDTH_M, abs=1e-9)

    # Exact 10 deg sideways lean reach: 8.19 mm crowned vs 9.92 mm full cylinder
    assert stock_roller_lean_reach_m(10.0) * 1000.0 == pytest.approx(8.19, abs=0.01)
    assert stock_roller_lean_reach_m(10.0, cylinder=True) * 1000.0 == pytest.approx(9.92, abs=0.01)

    stl = stock_roller_stl_bytes()
    assert len(stl) > 10_000 and (len(stl) - 84) % 50 == 0


def test_mujoco_cup_physics_passivity_and_momentum_conservation():
    """Verify MuJoCo model builds cleanly, conserves angular momentum, and drops cup torque to 0 when airborne."""
    mujoco = pytest.importorskip("mujoco")
    from sim.mujoco.ball_caster_sim import BallCasterCupPhysics
    from sim.mujoco.robot_model import stock_model

    xml, assets = stock_model(dt=0.001, caster_profile="pom25_ball")
    model = mujoco.MjModel.from_xml_string(xml, assets)
    caster_geom = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, "caster_contact")
    assert float(model.geom_size[caster_geom, 0]) == pytest.approx(BALL_CASTER_RADIUS_M, abs=1e-6)
    for h_name, _, _ in HOUSING_COLLISION_BOXES:
        assert mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, h_name) >= 0

    # Verify STEP crowned stock_axle (mesh) AND preserved stock_cylinder (cylinder) in MuJoCo
    xml_ax, assets_ax = stock_model(dt=0.001, caster_profile="stock_axle")
    m_ax = mujoco.MjModel.from_xml_string(xml_ax, assets_ax)
    cg_ax = mujoco.mj_name2id(m_ax, mujoco.mjtObj.mjOBJ_GEOM, "caster_contact")
    assert int(m_ax.geom_type[cg_ax]) == int(mujoco.mjtGeom.mjGEOM_MESH)
    assert "stock_caster_roller.obj" in assets_ax
    assert mujoco.mj_name2id(m_ax, mujoco.mjtObj.mjOBJ_JOINT, "caster_roller_hinge") >= 0

    xml_cyl, assets_cyl = stock_model(dt=0.001, caster_profile="stock_cylinder")
    m_cyl = mujoco.MjModel.from_xml_string(xml_cyl, assets_cyl)
    cg_cyl = mujoco.mj_name2id(m_cyl, mujoco.mjtObj.mjOBJ_GEOM, "caster_contact")
    assert int(m_cyl.geom_type[cg_cyl]) == int(mujoco.mjtGeom.mjGEOM_CYLINDER)
    assert float(m_cyl.geom_size[cg_cyl, 1]) == pytest.approx(0.5 * STOCK_ROLLER_WIDTH_M, abs=1e-6)

    data = mujoco.MjData(model)
    cup = BallCasterCupPhysics(model, BallCasterPhysicsParams.preset("dry_petg_pom"))
    for _ in range(100):
        cup.step(data)

    # Spin the ball while loaded on floor -> equal and opposite torque on caster vs chassis, passive dissipation
    data.qvel[cup.dof_adr + 1] = 25.0
    info = cup.apply(data)
    tau_ball = data.xfrc_applied[cup.caster_body, 3:6]
    tau_chassis = data.xfrc_applied[cup.chassis_body, 3:6]
    assert np.allclose(tau_ball + tau_chassis, 0.0, atol=1e-12)
    assert float(np.linalg.norm(tau_ball)) > 1e-3
    assert info["dissipated_power_w"] > 0.0
    assert info["housing_lip_contact_n"] == 0.0

    # Lift robot into the air -> zero floor contact -> near-zero cup torque
    data.qpos[2] = 0.25
    mujoco.mj_forward(model, data)
    info_air = cup.apply(data)
    assert info_air["caster_ground_load_n"] == 0.0
    assert float(np.linalg.norm(data.xfrc_applied[cup.caster_body, 3:6])) < 1e-3


def test_mujoco_yaw_advantage_slick_transition_and_gym_ball_lip_detection():
    """Run live MuJoCo A/B physics checks verifying yaw speedup, slick-floor slide->roll, and lip drag detection."""
    pytest.importorskip("mujoco")
    from sim.mujoco.ball_caster_sim import _run_flat_yaw_trial, _run_gym_ball_yaw_trial

    # 1. Flat grippy floor: cylindrical stock_axle roller stalls in yaw while Ø25 mm POM ball spins smoothly with 0 lip contact
    fixed_g = _run_flat_yaw_trial("stock_axle", None, floor_mu=0.86)
    pom_dry_g = _run_flat_yaw_trial("pom25_ball", "dry_petg_pom", floor_mu=0.86)
    assert pom_dry_g["mean_yaw_rate_rad_s"] > 5.0 * max(0.5, fixed_g["mean_yaw_rate_rad_s"])
    assert pom_dry_g["mean_roll_ratio"] >= 0.70
    assert pom_dry_g["max_housing_lip_contact_n"] == 0.0
    assert pom_dry_g["passive_ok"] is True

    # 2. Slick floor (mu = 0.18): dry PETG slides (low roll_ratio), PTFE-lubed switches to clean rolling!
    pom_dry_s = _run_flat_yaw_trial("pom25_ball", "dry_petg_pom", floor_mu=0.18, drive_torque_nm=0.016)
    pom_ptfe_s = _run_flat_yaw_trial("pom25_ball", "ptfe_lubed", floor_mu=0.18, drive_torque_nm=0.016)
    assert pom_ptfe_s["mean_roll_ratio"] > pom_dry_s["mean_roll_ratio"] + 0.35
    assert pom_ptfe_s["mean_roll_ratio"] >= 0.70

    # 3. Ø600 mm gym ball: firm ball has 0 lip drag and faster yaw than cylindrical stock_axle; soft ball triggers lip contact!
    gym_fixed = _run_gym_ball_yaw_trial("stock_axle", None, ball_diameter_mm=600, soft_pvc=False)
    gym_pom_firm = _run_gym_ball_yaw_trial("pom25_ball", "ptfe_lubed", ball_diameter_mm=600, soft_pvc=False)
    gym_pom_soft = _run_gym_ball_yaw_trial("pom25_ball", "dry_petg_pom", ball_diameter_mm=600, soft_pvc=True)
    assert gym_pom_firm["mean_yaw_rate_rad_s"] > 1.5 * max(0.2, gym_fixed["mean_yaw_rate_rad_s"])
    assert gym_pom_firm["max_housing_lip_contact_n"] == 0.0
    assert gym_pom_soft["max_housing_lip_contact_n"] > 0.2
