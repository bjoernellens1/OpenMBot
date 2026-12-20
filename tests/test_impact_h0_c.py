"""Host C99 compilation, parity, scenario, fail-closed, footprint, and timing tests
for firmware/core/impact_h0_fp32.c.

Uses ONLY Python standard library + pytest (zero optional NumPy/ML/MuJoCo deps)
so it runs live in GitHub Actions Linux Host tests CI.
"""

import ctypes
import json
import math
import pathlib
import shutil
import subprocess
import sys
import tempfile

import pytest

ROOT = pathlib.Path(__file__).resolve().parents[1]
CORE = ROOT / "firmware/core"
CC = shutil.which("cc") or shutil.which("gcc")

SAMPLE_RATE_HZ = 200.0
DT_S = 0.005
RING_LEN = 40
ACOUSTIC_BANDS = 4
IMPACT_WINDOW_SAMPLES = 4
PHYS_FEAT_DIM = 13
SURFACE_FEAT_DIM = 7
NUM_HYPOTHESES = 6
NUM_EXTERIOR_SECTORS = 9
MAX_SURFACE_NODES = 128
DEFAULT_SURFACE_COUNT = 121
H04_TEMPORAL_DIM = 14
H04_HIDDEN_DIM = 10
H04_SUST_DIM = 6
H04_SUST_WINDOW_SAMPLES = 20
BUDGET_RODATA_BYTES = 16384
BUDGET_STATE_RAM_BYTES = 8192

HEIGHT_NONE = 0
HEIGHT_LOW = 1
HEIGHT_MID = 2
HEIGHT_TOP = 3

HYP_STATIONARY_OBSTACLE = 0
HYP_MOVING_EXTERNAL_OBJECT = 1
HYP_SUSTAINED_EXTERNAL_PUSH = 2
HYP_GROUND_DISTURBANCE = 3
HYP_INTERNAL_DISTURBANCE = 4
HYP_UNKNOWN = 5

SLAM_NONE = 0
SLAM_INFLATE_UNCERTAINTY = 1
SLAM_UPDATE_MAP_AND_UNCERTAINTY = 2

SECTOR_FRONT = 0
SECTOR_FRONT_LEFT = 1
SECTOR_LEFT = 2
SECTOR_REAR_LEFT = 3
SECTOR_REAR = 4
SECTOR_REAR_RIGHT = 5
SECTOR_RIGHT = 6
SECTOR_FRONT_RIGHT = 7
SECTOR_TOP = 8
SECTOR_NONE = 255

TRIGGER_NONE = 0
TRIGGER_IMPULSIVE = 1
TRIGGER_SUSTAINED_MOMENTUM = 2
TRIGGER_BOTH = 3
TRIGGER_INVALID = 255

# Canonical stock mBot2 constants matching IMPACT_H0_MBOT2_BODY in impact_h0_fp32.c
MASS_KG = 0.50212303
COM_M = (0.020556685, -1.7235548e-5, 0.014440273)
IMU_LEVER_M = (-0.046556685, -0.0019827645, 0.036239727)
MIC_XYZ_M = (-0.002, 0.022, 0.05768)
INERTIA = (
    (6.7977530e-4, 2.5386019e-5, 2.7717502e-5),
    (2.5386019e-5, 9.6922398e-4, -4.5183513e-7),
    (2.7717502e-5, -4.5183513e-7, 1.2061504e-3),
)
INV_INERTIA = (
    (1473.8983, -38.620298, -33.884853),
    (-38.620298, 1032.7654, 1.2743833),
    (-33.884853, 1.2743833, 829.86317),
)
WHEEL_RADIUS_M = 0.03225
BODY_RADIUS_M = 0.08000
GRAVITY_MPS2 = 9.80665


class ImpactH0SurfaceNode(ctypes.Structure):
    _fields_ = [
        ("x", ctypes.c_float),
        ("y", ctypes.c_float),
        ("z", ctypes.c_float),
        ("nx", ctypes.c_float),
        ("ny", ctypes.c_float),
        ("nz", ctypes.c_float),
        ("sector_id", ctypes.c_uint8),
        ("pad", ctypes.c_uint8 * 3),
    ]


class ImpactH0Weights(ctypes.Structure):
    _fields_ = [
        ("p_mean", ctypes.c_float * PHYS_FEAT_DIM),
        ("p_std", ctypes.c_float * PHYS_FEAT_DIM),
        ("w_hyp", (ctypes.c_float * PHYS_FEAT_DIM) * NUM_HYPOTHESES),
        ("b_hyp", ctypes.c_float * NUM_HYPOTHESES),
        ("w_surface", ctypes.c_float * SURFACE_FEAT_DIM),
        ("temperature", ctypes.c_float),
    ]


class ImpactH0Model(ctypes.Structure):
    _fields_ = [
        ("weights", ctypes.POINTER(ImpactH0Weights)),
        ("surface_nodes", ctypes.POINTER(ImpactH0SurfaceNode)),
        ("num_surface_nodes", ctypes.c_uint16),
        ("pad", ctypes.c_uint16),
    ]


class ImpactH04Weights(ctypes.Structure):
    _fields_ = [
        ("base", ImpactH0Weights),
        ("w_sust", ctypes.c_float * H04_SUST_DIM),
        ("b_sust", ctypes.c_float),
        ("w_rel", ctypes.c_float * 4),
        ("alpha_unc", ctypes.c_float),
        ("t_mean", ctypes.c_float * H04_TEMPORAL_DIM),
        ("t_std", ctypes.c_float * H04_TEMPORAL_DIM),
        ("t_w1", (ctypes.c_float * H04_HIDDEN_DIM) * H04_TEMPORAL_DIM),
        ("t_b1", ctypes.c_float * H04_HIDDEN_DIM),
        ("t_w2_hyp", (ctypes.c_float * NUM_HYPOTHESES) * H04_HIDDEN_DIM),
        ("t_b2_hyp", ctypes.c_float * NUM_HYPOTHESES),
        ("t_w2_surf", (ctypes.c_float * SURFACE_FEAT_DIM) * H04_HIDDEN_DIM),
        ("t_b2_surf", ctypes.c_float * SURFACE_FEAT_DIM),
        ("contact_threshold", ctypes.c_float),
        ("sust_threshold", ctypes.c_float),
    ]


class ImpactH04Model(ctypes.Structure):
    _fields_ = [
        ("weights", ctypes.POINTER(ImpactH04Weights)),
        ("surface_nodes", ctypes.POINTER(ImpactH0SurfaceNode)),
        ("num_surface_nodes", ctypes.c_uint16),
        ("pad", ctypes.c_uint16),
    ]


class ImpactH0ModalityMask(ctypes.Structure):
    _fields_ = [
        ("imu_valid", ctypes.c_uint8),
        ("encoder_valid", ctypes.c_uint8),
        ("mic_valid", ctypes.c_uint8),
        ("map_valid", ctypes.c_uint8),
    ]


class ImpactH0Sample(ctypes.Structure):
    _fields_ = [
        ("accel_imu", ctypes.c_float * 3),
        ("gyro", ctypes.c_float * 3),
        ("up", ctypes.c_float * 3),
        ("cmd_v_mps", ctypes.c_float),
        ("cmd_w_rads", ctypes.c_float),
        ("wheel_v_mps", ctypes.c_float),
        ("wheel_w_rads", ctypes.c_float),
        ("acoustic_bands", ctypes.c_float * ACOUSTIC_BANDS),
        ("imu_valid", ctypes.c_uint8),
        ("encoder_valid", ctypes.c_uint8),
        ("mic_valid", ctypes.c_uint8),
        ("map_valid", ctypes.c_uint8),
    ]


class ImpactH0TriggerConfig(ctypes.Structure):
    _fields_ = [
        ("accel_impulse_thresh_mps2", ctypes.c_float),
        ("gyro_impulse_thresh_rads", ctypes.c_float),
        ("alpha_impulse_thresh_rads2", ctypes.c_float),
        ("momentum_int_thresh_ns", ctypes.c_float),
        ("momentum_decay", ctypes.c_float),
    ]


class ImpactH0SlamObstacle(ctypes.Structure):
    _fields_ = [
        ("x", ctypes.c_float),
        ("y", ctypes.c_float),
    ]


class ImpactH0Scratch(ctypes.Structure):
    _fields_ = [
        ("a_pred", (ctypes.c_float * 3) * RING_LEN),
        ("alpha_pred", (ctypes.c_float * 3) * RING_LEN),
        ("a_res", (ctypes.c_float * 3) * RING_LEN),
        ("alpha_res", (ctypes.c_float * 3) * RING_LEN),
        ("a_mag", ctypes.c_float * RING_LEN),
        ("score", ctypes.c_float * RING_LEN),
        ("sort_tmp", ctypes.c_float * RING_LEN),
        ("surface_logits", ctypes.c_float * MAX_SURFACE_NODES),
    ]


class ImpactH0State(ctypes.Structure):
    _fields_ = [
        ("ring", ImpactH0Sample * RING_LEN),
        ("scratch", ImpactH0Scratch),
        ("momentum_res_int", ctypes.c_float * 3),
        ("prev_gyro", ctypes.c_float * 3),
        ("last_impulse_res_mps2", ctypes.c_float),
        ("last_momentum_int_ns", ctypes.c_float),
        ("head", ctypes.c_uint16),
        ("filled", ctypes.c_uint16),
        ("has_prev", ctypes.c_uint8),
        ("fault", ctypes.c_uint8),
        ("pad", ctypes.c_uint8 * 2),
    ]


class ImpactH0EstimateOut(ctypes.Structure):
    _fields_ = [
        ("surface_probs", ctypes.c_float * MAX_SURFACE_NODES),
        ("sector_probs", ctypes.c_float * NUM_EXTERIOR_SECTORS),
        ("contact_point_m", ctypes.c_float * 3),
        ("contact_normal", ctypes.c_float * 3),
        ("contact_normal_xy", ctypes.c_float * 2),
        ("impulse_6d", ctypes.c_float * 6),
        ("hypothesis_probs", ctypes.c_float * NUM_HYPOTHESES),
        ("phys_features", ctypes.c_float * PHYS_FEAT_DIM),
        ("surface_entropy_nats", ctypes.c_float),
        ("localization_confidence", ctypes.c_float),
        ("line_miss_m", ctypes.c_float),
        ("energy_ratio_rho", ctypes.c_float),
        ("contact_probability", ctypes.c_float),
        ("num_surface_probs", ctypes.c_uint16),
        ("impact_sector", ctypes.c_uint8),
        ("bumper_zone", ctypes.c_uint8),
        ("height_band", ctypes.c_uint8),
        ("top_hypothesis", ctypes.c_uint8),
        ("slam_action", ctypes.c_uint8),
        ("is_contact", ctypes.c_bool),
        ("valid", ctypes.c_bool),
    ]


class ImpactH0Footprint(ctypes.Structure):
    _fields_ = [
        ("learned_param_bytes", ctypes.c_size_t),
        ("cad_surface_table_bytes", ctypes.c_size_t),
        ("rigid_body_const_bytes", ctypes.c_size_t),
        ("streaming_buffer_bytes", ctypes.c_size_t),
        ("working_scratch_bytes", ctypes.c_size_t),
        ("total_const_rodata_bytes", ctypes.c_size_t),
        ("total_state_ram_bytes", ctypes.c_size_t),
    ]


@pytest.fixture(scope="module")
def lib():
    if CC is None:
        pytest.skip("no C compiler")
    if sys.platform == "win32":
        pytest.skip("uses POSIX shared library and clock_gettime host harness")
    out = pathlib.Path(tempfile.mkdtemp()) / "impact_h0.so"
    subprocess.run(
        [
            CC, "-O2", "-std=c99", "-Wall", "-Wextra", "-Werror",
            "-shared", "-fPIC", "-I", str(CORE),
            str(CORE / "impact_h0_fp32.c"),
            str(ROOT / "tests/impact_h0_host.c"),
            "-o", str(out), "-lm",
        ],
        check=True,
        timeout=60,
    )
    so = ctypes.CDLL(str(out))
    so.impact_h0_reset.argtypes = [ctypes.POINTER(ImpactH0State)]
    so.impact_h0_default_model.argtypes = [ctypes.POINTER(ImpactH0Model)]
    so.impact_h0_default_weights.argtypes = []
    so.impact_h0_default_weights.restype = ctypes.POINTER(ImpactH0Weights)
    so.impact_h0_default_surface_nodes.argtypes = [ctypes.POINTER(ctypes.c_uint16)]
    so.impact_h0_default_surface_nodes.restype = ctypes.POINTER(ImpactH0SurfaceNode)
    so.impact_h0_default_trigger_config.argtypes = [ctypes.POINTER(ImpactH0TriggerConfig)]
    so.impact_h0_check_trigger.argtypes = [
        ctypes.POINTER(ImpactH0State),
        ctypes.POINTER(ImpactH0Sample),
        ctypes.POINTER(ImpactH0TriggerConfig),
        ctypes.POINTER(ctypes.c_int),
    ]
    so.impact_h0_check_trigger.restype = ctypes.c_bool
    so.impact_h0_estimate.argtypes = [
        ctypes.POINTER(ImpactH0State),
        ctypes.POINTER(ImpactH0Model),
        ctypes.POINTER(ImpactH0ModalityMask),
        ctypes.POINTER(ImpactH0SlamObstacle),
        ctypes.c_uint16,
        ctypes.POINTER(ImpactH0EstimateOut),
    ]
    so.impact_h0_estimate.restype = ctypes.c_bool
    so.impact_h0_get_footprint.argtypes = [
        ctypes.POINTER(ImpactH0Model),
        ctypes.POINTER(ImpactH0Footprint),
    ]
    so.impact_h0_get_footprint.restype = ctypes.c_bool
    so.impact_h04_host_default_weights.argtypes = []
    so.impact_h04_host_default_weights.restype = ctypes.POINTER(ImpactH04Weights)
    so.impact_h04_host_default_model.argtypes = []
    so.impact_h04_host_default_model.restype = ctypes.POINTER(ImpactH04Model)
    so.impact_h04_estimate.argtypes = [
        ctypes.POINTER(ImpactH0State),
        ctypes.POINTER(ImpactH04Model),
        ctypes.c_void_p,
        ctypes.c_size_t,
        ctypes.POINTER(ImpactH0EstimateOut),
    ]
    so.impact_h04_estimate.restype = ctypes.c_bool
    so.impact_h04_estimate_ex.argtypes = [
        ctypes.POINTER(ImpactH0State),
        ctypes.POINTER(ImpactH04Model),
        ctypes.POINTER(ImpactH0ModalityMask),
        ctypes.c_void_p,
        ctypes.c_size_t,
        ctypes.POINTER(ImpactH0EstimateOut),
    ]
    so.impact_h04_estimate_ex.restype = ctypes.c_bool
    so.impact_h04_get_footprint.argtypes = [
        ctypes.POINTER(ImpactH04Model),
        ctypes.POINTER(ImpactH0Footprint),
    ]
    so.impact_h04_get_footprint.restype = ctypes.c_bool
    so.impact_h0_bench_trigger_ns.argtypes = [ctypes.c_long]
    so.impact_h0_bench_trigger_ns.restype = ctypes.c_double
    so.impact_h0_bench_estimate_ns.argtypes = [ctypes.POINTER(ImpactH0Model), ctypes.c_long]
    so.impact_h0_bench_estimate_ns.restype = ctypes.c_double
    so.impact_h04_bench_estimate_ns.argtypes = [ctypes.POINTER(ImpactH04Model), ctypes.c_long]
    so.impact_h04_bench_estimate_ns.restype = ctypes.c_double
    return so


# ------------------------------------------------------------------ Pure-Python stdlib reference


def _dot3(a, b):
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]


def _norm3(a):
    return math.sqrt(a[0] * a[0] + a[1] * a[1] + a[2] * a[2])


def _cross3(a, b):
    return (
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    )


def _mat3_vec(m, v):
    return (
        m[0][0] * v[0] + m[0][1] * v[1] + m[0][2] * v[2],
        m[1][0] * v[0] + m[1][1] * v[1] + m[1][2] * v[2],
        m[2][0] * v[0] + m[2][1] * v[1] + m[2][2] * v[2],
    )


def _clamp(x, lo, hi):
    return lo if x < lo else (hi if x > hi else x)


def _sigmoid(x):
    if x >= 0.0:
        return 1.0 / (1.0 + math.exp(-min(x, 40.0)))
    z = math.exp(max(x, -40.0))
    return z / (1.0 + z)


def _median(vals):
    s = sorted(vals)
    n = len(s)
    if n % 2 == 1:
        return s[n // 2]
    return 0.5 * (s[n // 2 - 1] + s[n // 2])


def _softmax(logits):
    mx = max(logits)
    ex = [math.exp(v - mx) for v in logits]
    s = sum(ex)
    return [e / s for e in ex]


def _make_sample(
    accel=(0.0, 0.0, GRAVITY_MPS2),
    gyro=(0.0, 0.0, 0.0),
    up=(0.0, 0.0, 1.0),
    cmd_v=0.0,
    cmd_w=0.0,
    wheel_v=0.0,
    wheel_w=0.0,
    acoustic=(0.001, 0.001, 0.001, 0.003),
    imu_valid=1,
    encoder_valid=1,
    mic_valid=1,
    map_valid=0,
):
    return ImpactH0Sample(
        (ctypes.c_float * 3)(*accel),
        (ctypes.c_float * 3)(*gyro),
        (ctypes.c_float * 3)(*up),
        float(cmd_v),
        float(cmd_w),
        float(wheel_v),
        float(wheel_w),
        (ctypes.c_float * ACOUSTIC_BANDS)(*acoustic),
        int(imu_valid),
        int(encoder_valid),
        int(mic_valid),
        int(map_valid),
    )


def _synth_rigid_body_impulse_window(
    *,
    contact_pt_m,
    force_body_n,
    pulse_start=18,
    pulse_len=4,
    v_pre=0.0,
    w_pre=0.0,
    cmd_v_pre=0.0,
    cmd_v_post=None,
    v_post=None,
    mic_valid=1,
    audio_burst_scale=1.0,
    map_valid=0,
):
    """Synthesize a physically consistent 40-frame (200 ms @ 200 Hz) rigid-body IMU trace
    with exact IMU_XYZ lever-arm acceleration: a_imu = a_com + g + alpha x d + omega x (omega x d).
    """
    if cmd_v_post is None:
        cmd_v_post = cmd_v_pre
    r_rel = (contact_pt_m[0] - COM_M[0], contact_pt_m[1] - COM_M[1], contact_pt_m[2] - COM_M[2])
    tau_peak = _cross3(r_rel, force_body_n)
    alpha_peak = _mat3_vec(INV_INERTIA, tau_peak)
    a_com_peak = (force_body_n[0] / MASS_KG, force_body_n[1] / MASS_KG, force_body_n[2] / MASS_KG)

    # Half-sine envelope for short impacts; smooth flat-top trapezoid for sustained pushes
    env = [0.0] * RING_LEN
    for k in range(pulse_start, min(RING_LEN, pulse_start + pulse_len)):
        u = (k - pulse_start + 0.5) / float(pulse_len)
        if pulse_len <= 6:
            env[k] = math.sin(math.pi * u)
        else:
            env[k] = 1.0

    # Integrate omega and v_com causally
    omega = [(0.0, 0.0, w_pre) for _ in range(RING_LEN)]
    for k in range(1, RING_LEN):
        e_mid = 0.5 * (env[k - 1] + env[k])
        omega[k] = (
            omega[k - 1][0] + alpha_peak[0] * e_mid * DT_S,
            omega[k - 1][1] + alpha_peak[1] * e_mid * DT_S,
            omega[k - 1][2] + alpha_peak[2] * e_mid * DT_S,
        )

    samples = []
    v_cur = v_pre
    for k in range(RING_LEN):
        # Compute alpha_k matching discrete derivative of omega so IMU matches Euler
        if k == 0:
            alp = tuple((omega[1][i] - omega[0][i]) / DT_S for i in range(3))
        elif k == RING_LEN - 1:
            alp = tuple((omega[k][i] - omega[k - 1][i]) / DT_S for i in range(3))
        else:
            alp = tuple((omega[k + 1][i] - omega[k - 1][i]) / (2.0 * DT_S) for i in range(3))
        e = env[k]
        a_com = (a_com_peak[0] * e, a_com_peak[1] * e, a_com_peak[2] * e)
        tang = _cross3(alp, IMU_LEVER_M)
        cent = _cross3(omega[k], _cross3(omega[k], IMU_LEVER_M))
        a_imu = (
            a_com[0] + tang[0] + cent[0],
            a_com[1] + tang[1] + cent[1],
            a_com[2] + GRAVITY_MPS2 + tang[2] + cent[2],
        )
        if k > 0 and e > 0.0:
            v_cur += a_com[0] * DT_S
        if v_post is not None and k >= pulse_start + pulse_len:
            v_cur = v_post
        cv = cmd_v_pre if k < pulse_start else cmd_v_post

        # Streaming 4-band acoustic energy
        if mic_valid and e > 0.05 and audio_burst_scale > 0.0:
            d_mic = _norm3(tuple(contact_pt_m[i] - MIC_XYZ_M[i] for i in range(3)))
            h2l = 1.6 * math.exp(-14.0 * d_mic)
            e_low = 0.08 * audio_burst_scale * e
            e_high = e_low * h2l
            e_mid = 0.06 * audio_burst_scale * e
            ac = (e_low, e_mid, e_high, e_low + e_mid + e_high)
        elif mic_valid:
            ac = (0.0004, 0.0003, 0.0003, 0.0010)
        else:
            ac = (0.0, 0.0, 0.0, 0.0)

        samples.append(
            _make_sample(
                accel=a_imu,
                gyro=omega[k],
                up=(0.0, 0.0, 1.0),
                cmd_v=cv,
                cmd_w=0.0,
                wheel_v=v_cur,
                wheel_w=omega[k][2],
                acoustic=ac,
                imu_valid=1,
                encoder_valid=1,
                mic_valid=mic_valid,
                map_valid=map_valid,
            )
        )
    return samples


def _py_reference_estimate(samples, nodes, weights, modality=None, slam_obstacles=()):
    """Independent pure-Python reference of the H0 physics residuals, surface scores,
    temperature-scaled 6-hypothesis softmax, and SLAM action.
    """
    n = len(samples)
    latest = samples[-1]
    imu_valid = latest.imu_valid if modality is None else modality[0]
    enc_valid = latest.encoder_valid if modality is None else modality[1]
    mic_valid = latest.mic_valid if modality is None else modality[2]
    map_valid = latest.map_valid if modality is None else modality[3]
    has_imu = 1.0 if imu_valid else 0.0
    has_enc = 1.0 if enc_valid else 0.0

    pitch_lever = COM_M[2] + WHEEL_RADIUS_M
    iyy = INERTIA[1][1]

    a_pred_list, alpha_pred_list, a_res_list, alpha_res_list = [], [], [], []
    a_mag, score = [], []
    for k in range(n):
        sk = samples[k]
        sp = samples[max(0, k - 1)]
        sn = samples[min(n - 1, k + 1)]
        span_dt = DT_S if (k == 0 or k == n - 1) else (2.0 * DT_S)

        omega = tuple(sk.gyro[i] * has_imu for i in range(3))
        a_imu = tuple(sk.accel_imu[i] * has_imu for i in range(3))
        alpha_meas = tuple((sn.gyro[i] - sp.gyro[i]) * has_imu / span_dt for i in range(3))

        un = _norm3(sk.up)
        u_up = tuple(sk.up[i] / un for i in range(3)) if un > 1e-6 else (0.0, 0.0, 1.0)
        grav = tuple(GRAVITY_MPS2 * u_up[i] * has_imu for i in range(3))
        tang = _cross3(alpha_meas, IMU_LEVER_M)
        cent = _cross3(omega, _cross3(omega, IMU_LEVER_M))
        a_com_dyn = tuple(a_imu[i] - grav[i] - tang[i] - cent[i] for i in range(3))

        if imu_valid and enc_valid:
            wdv = (sn.wheel_v_mps - sp.wheel_v_mps) / span_dt
            wdw = (sn.wheel_w_rads - sp.wheel_w_rads) / span_dt
            cmd_ax = _clamp((sk.cmd_v_mps - sk.wheel_v_mps) / 0.085, -5.5, 5.5)
            cmd_aw = _clamp((sk.cmd_w_rads - sk.wheel_w_rads) / 0.070, -18.0, 18.0)
            if cmd_ax * wdv > 0.0:
                mag = min(abs(cmd_ax), max(abs(wdv), 0.75 * abs(cmd_ax)))
                ax_p = mag if cmd_ax >= 0.0 else -mag
            else:
                ax_p = 0.55 * cmd_ax
            a_p = (ax_p, sk.wheel_v_mps * sk.wheel_w_rads, 0.0)
            ap_y = _clamp(-0.22 * MASS_KG * ax_p * pitch_lever / iyy, -25.0, 25.0)
            if cmd_aw * wdw > 0.0:
                mag = min(abs(cmd_aw), max(abs(wdw), 0.75 * abs(cmd_aw)))
                ap_z = mag if cmd_aw >= 0.0 else -mag
            else:
                ap_z = 0.55 * cmd_aw
            al_p = (0.0, ap_y, ap_z)
        else:
            a_p = (0.0, 0.0, 0.0)
            al_p = (0.0, 0.0, 0.0)

        a_r = tuple(a_com_dyn[i] - a_p[i] for i in range(3))
        al_r = tuple(alpha_meas[i] - al_p[i] for i in range(3))
        a_pred_list.append(a_p)
        alpha_pred_list.append(al_p)
        a_res_list.append(a_r)
        alpha_res_list.append(al_r)
        am = _norm3(a_r)
        alm = _norm3(al_r)
        a_mag.append(am)
        score.append(max(am / 5.5, alm / 35.0))

    peak_idx = 0
    for k in range(1, n):
        if score[k] > score[peak_idx]:
            peak_idx = k

    onset_floor = min(max(0.25 * score[peak_idx], 0.45), 0.75 * score[peak_idx])
    onset_idx = peak_idx
    while onset_idx > 0 and (peak_idx - (onset_idx - 1)) <= IMPACT_WINDOW_SAMPLES and score[onset_idx - 1] >= onset_floor:
        onset_idx -= 1

    half_peak = 0.5 * max(a_mag[peak_idx], 1e-6)
    left_idx = peak_idx
    while left_idx > 0 and a_mag[left_idx - 1] >= half_peak:
        left_idx -= 1
    right_idx = peak_idx
    while right_idx + 1 < n and a_mag[right_idx + 1] >= half_peak:
        right_idx += 1
    pulse_ms = (right_idx - left_idx) * DT_S * 1000.0 if right_idx > left_idx else DT_S * 1000.0

    peak_jerk = 0.0
    for k in range(max(0, onset_idx - 1), min(n - 1, right_idx + 1) + 1):
        kp, kn = max(0, k - 1), min(n - 1, k + 1)
        span_dt = DT_S if (k == 0 or k == n - 1) else (2.0 * DT_S)
        da = tuple((a_res_list[kn][i] - a_res_list[kp][i]) / span_dt for i in range(3))
        peak_jerk = max(peak_jerk, _norm3(da))

    i0 = max(0, onset_idx - 1)
    i1 = onset_idx + IMPACT_WINDOW_SAMPLES
    if i1 >= n:
        i1 = n - 1
        i0 = min(i0, max(0, i1 - IMPACT_WINDOW_SAMPLES))

    dv_int = [0.0, 0.0, 0.0]
    ap_int = [0.0, 0.0, 0.0]
    gc_int = [0.0, 0.0, 0.0]
    for k in range(i0, i1 + 1):
        sk = samples[k]
        wt = 0.5 * DT_S if (k == i0 or k == i1) else DT_S
        omega = tuple(sk.gyro[i] * has_imu for i in range(3))
        a_imu = tuple(sk.accel_imu[i] * has_imu for i in range(3))
        un = _norm3(sk.up)
        u_up = tuple(sk.up[i] / un for i in range(3)) if un > 1e-6 else (0.0, 0.0, 1.0)
        grav = tuple(GRAVITY_MPS2 * u_up[i] * has_imu for i in range(3))
        cent = _cross3(omega, _cross3(omega, IMU_LEVER_M))
        w_iw = _cross3(omega, _mat3_vec(INERTIA, omega))
        for i in range(3):
            dv_int[i] += wt * (a_imu[i] - grav[i] - cent[i] - a_pred_list[k][i])
            ap_int[i] += wt * alpha_pred_list[k][i]
            gc_int[i] += wt * w_iw[i]

    dw = tuple((samples[i1].gyro[i] - samples[i0].gyro[i]) * has_imu for i in range(3))
    dw_res = tuple(dw[i] - ap_int[i] for i in range(3))
    dw_d = _cross3(dw, IMU_LEVER_M)
    J = tuple(MASS_KG * (dv_int[i] - dw_d[i]) for i in range(3))
    i_dw = _mat3_vec(INERTIA, dw_res)
    L = tuple(i_dw[i] + gc_int[i] for i in range(3))
    j_mag = _norm3(J)
    l_mag = _norm3(L)
    j_horiz = math.hypot(J[0], J[1])

    v_pre = _median([samples[k].wheel_v_mps for k in range(onset_idx + 1)]) if enc_valid else 0.0
    w_pre = _median([samples[k].wheel_w_rads for k in range(onset_idx + 1)]) if enc_valid else 0.0
    c_lo, c_hi = max(0, onset_idx - 12), min(n - 1, onset_idx + 12)
    cmd_step_v = (
        max(samples[k].cmd_v_mps for k in range(c_lo, c_hi + 1))
        - min(samples[k].cmd_v_mps for k in range(c_lo, c_hi + 1))
    ) if enc_valid else 0.0
    cmd_step_w = (
        max(samples[k].cmd_w_rads for k in range(c_lo, c_hi + 1))
        - min(samples[k].cmd_w_rads for k in range(c_lo, c_hi + 1))
    ) if enc_valid else 0.0

    v_pre_vec = (v_pre, 0.0, 0.0)
    w_pre_vec = (0.0, 0.0, w_pre)
    k_imp = 0.5 * _dot3(J, J) / MASS_KG + 0.5 * _dot3(L, _mat3_vec(INV_INERTIA, L))
    delta_k = _dot3(v_pre_vec, J) + _dot3(w_pre_vec, L) + k_imp
    rho_k = _clamp(delta_k / max(k_imp, 1e-9), -4.0, 4.0)
    pre_speed = abs(v_pre) + BODY_RADIUS_M * abs(w_pre)
    is_top_like = (J[2] < -0.015) and (abs(J[2]) > 0.9 * max(j_horiz, 1e-6))
    if is_top_like:
        p_ext = 0.95
    elif enc_valid and pre_speed < 0.045:
        p_ext = 0.95
    elif enc_valid:
        p_ext = _sigmoid((rho_k - 0.18) / 0.24)
    else:
        p_ext = 0.35
    w_self = 1.0 - p_ext

    ac_snr, ac_h2l = 0.0, 0.5
    if mic_valid:
        pre_end = max(1, onset_idx)
        e_pre = sum(samples[k].acoustic_bands[3] for k in range(pre_end)) / pre_end
        imp_cnt = i1 - i0 + 1
        sum_low = sum(samples[k].acoustic_bands[0] for k in range(i0, i1 + 1))
        sum_high = sum(samples[k].acoustic_bands[2] for k in range(i0, i1 + 1))
        e_imp = sum(samples[k].acoustic_bands[3] for k in range(i0, i1 + 1)) / imp_cnt
        ac_snr = _clamp(10.0 * math.log10(max(e_imp, 1e-9) / max(e_pre, 1e-9)), -10.0, 40.0)
        ac_h2l = min((sum_high + 1e-9) / (sum_low + 1e-9), 3.0)

    j_hat = tuple(J[i] / j_mag for i in range(3)) if j_mag > 1e-9 else (0.0, 0.0, 0.0)
    v_scale = max(0.08, abs(v_pre) + BODY_RADIUS_M * abs(w_pre))
    min_moment_err = 1e9
    surf_logits = []
    for nd in nodes:
        pt = (nd.x, nd.y, nd.z)
        nrm = (nd.nx, nd.ny, nd.nz)
        r_rel = tuple(pt[i] - COM_M[i] for i in range(3))
        lp = _cross3(r_rel, J)
        merr = _norm3(tuple(lp[i] - L[i] for i in range(3))) / max(j_mag, 1e-6)
        min_moment_err = min(min_moment_err, merr)
        comp = -_dot3(nrm, j_hat)
        vp = tuple(v_pre_vec[i] + _cross3(w_pre_vec, pt)[i] for i in range(3))
        v_app = math.tanh(_dot3(vp, nrm) / v_scale) * has_enc
        v_opp = math.tanh(-_dot3(vp, j_hat) / v_scale) * has_enc
        if mic_valid:
            d_mic = _norm3(tuple(pt[i] - MIC_XYZ_M[i] for i in range(3)))
            exp_h2l = 1.6 * math.exp(-14.0 * d_mic)
            ac_term = -0.5 * (math.log((ac_h2l + 0.08) / (exp_h2l + 0.08)) / 1.8) ** 2
        else:
            ac_term = 0.0
        if map_valid and slam_obstacles:
            min_d = min([0.15] + [math.hypot(pt[0] - ox, pt[1] - oy) for ox, oy in slam_obstacles])
            slam_term = -w_self * 0.5 * (min_d / 0.030) ** 2
        else:
            slam_term = 0.0
        sf = (
            -0.5 * (merr / 0.012) ** 2,
            -0.5 * (max(0.0, 0.15 - comp) / 0.16) ** 2,
            comp,
            w_self * v_app,
            w_self * v_opp,
            ac_term,
            slam_term,
        )
        surf_logits.append(sum(sf[i] * weights.w_surface[i] for i in range(SURFACE_FEAT_DIM)))

    surf_probs = _softmax(surf_logits)
    phys_feat = [
        j_mag, l_mag * 100.0, a_mag[peak_idx], peak_jerk * 0.001,
        pulse_ms * 0.01, rho_k, pre_speed, cmd_step_v, cmd_step_w,
        J[2] / max(j_horiz, 0.01), (ac_snr * 0.1) if mic_valid else 0.0,
        min_moment_err * 100.0, 1.0 if is_top_like else 0.0,
    ]
    xpn = [(phys_feat[j] - weights.p_mean[j]) / weights.p_std[j] for j in range(PHYS_FEAT_DIM)]
    hyp_logits = [
        (weights.b_hyp[c] + sum(weights.w_hyp[c][j] * xpn[j] for j in range(PHYS_FEAT_DIM))) / weights.temperature
        for c in range(NUM_HYPOTHESES)
    ]
    hyp_probs = _softmax(hyp_logits)
    top_hyp = max(range(NUM_HYPOTHESES), key=lambda c: hyp_probs[c])
    contact_prob = hyp_probs[0] + hyp_probs[1] + hyp_probs[2]
    is_contact = (contact_prob >= 0.5) and (j_mag >= 0.022)
    if not is_contact or top_hyp in (HYP_INTERNAL_DISTURBANCE, HYP_GROUND_DISTURBANCE):
        slam_action = SLAM_NONE
    elif top_hyp == HYP_STATIONARY_OBSTACLE:
        slam_action = SLAM_UPDATE_MAP_AND_UNCERTAINTY
    else:
        slam_action = SLAM_INFLATE_UNCERTAINTY

    return {
        "impulse_6d": J + L,
        "phys_features": phys_feat,
        "surface_probs": surf_probs,
        "hypothesis_probs": hyp_probs,
        "top_hypothesis": top_hyp,
        "is_contact": is_contact,
        "slam_action": slam_action,
    }


def _push_window(lib, state, samples, cfg=None):
    lib.impact_h0_reset(ctypes.byref(state))
    reasons = []
    fired_any = False
    for s in samples:
        reason = ctypes.c_int(0)
        fired = lib.impact_h0_check_trigger(
            ctypes.byref(state),
            ctypes.byref(s),
            ctypes.byref(cfg) if cfg is not None else None,
            ctypes.byref(reason),
        )
        fired_any = fired_any or bool(fired)
        reasons.append(reason.value)
    return fired_any, reasons


# ------------------------------------------------------------------ Tests


def test_c99_h0_fp32_parity_with_temperature_and_slam_prior(lib):
    model = ImpactH0Model()
    lib.impact_h0_default_model(ctypes.byref(model))
    n_nodes = ctypes.c_uint16(0)
    nodes_ptr = lib.impact_h0_default_surface_nodes(ctypes.byref(n_nodes))
    assert n_nodes.value == DEFAULT_SURFACE_COUNT
    nodes = [nodes_ptr[i] for i in range(n_nodes.value)]

    # Test both default temperature (1.32) and custom temperature (2.15) with SLAM map prior.
    base_w = lib.impact_h0_default_weights().contents
    custom_w = ImpactH0Weights()
    ctypes.memmove(ctypes.byref(custom_w), ctypes.byref(base_w), ctypes.sizeof(ImpactH0Weights))
    custom_w.temperature = 2.15

    custom_model = ImpactH0Model(
        ctypes.pointer(custom_w),
        model.surface_nodes,
        model.num_surface_nodes,
        0,
    )

    samples = _synth_rigid_body_impulse_window(
        contact_pt_m=(0.108, 0.015, 0.016),
        force_body_n=(-18.0, -2.5, 0.0),
        pulse_start=18,
        pulse_len=4,
        v_pre=0.45,
        cmd_v_pre=0.45,
        mic_valid=1,
        map_valid=1,
    )
    obstacles = (ImpactH0SlamObstacle * 2)(
        ImpactH0SlamObstacle(0.115, 0.010),
        ImpactH0SlamObstacle(-0.300, 0.250),
    )

    for test_model, test_w in ((model, base_w), (custom_model, custom_w)):
        state = ImpactH0State()
        fired, _ = _push_window(lib, state, samples)
        assert fired

        out = ImpactH0EstimateOut()
        ok = lib.impact_h0_estimate(
            ctypes.byref(state),
            ctypes.byref(test_model),
            None,
            obstacles,
            2,
            ctypes.byref(out),
        )
        assert ok and out.valid

        ref = _py_reference_estimate(
            samples,
            nodes,
            test_w,
            slam_obstacles=[(0.115, 0.010), (-0.300, 0.250)],
        )

        for i in range(6):
            assert out.impulse_6d[i] == pytest.approx(ref["impulse_6d"][i], abs=1e-4)
        for i in range(PHYS_FEAT_DIM):
            assert out.phys_features[i] == pytest.approx(ref["phys_features"][i], abs=1e-4)
        for i in range(DEFAULT_SURFACE_COUNT):
            assert out.surface_probs[i] == pytest.approx(ref["surface_probs"][i], abs=1e-4)
        for i in range(NUM_HYPOTHESES):
            assert out.hypothesis_probs[i] == pytest.approx(ref["hypothesis_probs"][i], abs=1e-4)
        assert sum(out.hypothesis_probs[i] for i in range(NUM_HYPOTHESES)) == pytest.approx(1.0, abs=1e-5)
        assert sum(out.surface_probs[i] for i in range(out.num_surface_probs)) == pytest.approx(1.0, abs=1e-5)
        assert out.top_hypothesis == ref["top_hypothesis"]
        assert out.is_contact == ref["is_contact"]
        assert out.slam_action == ref["slam_action"]


def test_c99_h0_canonical_scenarios_and_dual_trigger(lib):
    model = ImpactH0Model()
    lib.impact_h0_default_model(ctypes.byref(model))
    state = ImpactH0State()
    out = ImpactH0EstimateOut()

    # 1. Front self-induced collision -> stationary_obstacle + IMPACT_SLAM_UPDATE_MAP_AND_UNCERTAINTY
    front_samples = _synth_rigid_body_impulse_window(
        contact_pt_m=(0.108, 0.0, 0.016),
        force_body_n=(-20.0, 0.0, 0.0),
        pulse_start=18,
        pulse_len=4,
        v_pre=0.50,
        cmd_v_pre=0.50,
        mic_valid=1,
    )
    fired, reasons = _push_window(lib, state, front_samples)
    assert fired
    assert any(r in (TRIGGER_IMPULSIVE, TRIGGER_BOTH) for r in reasons)
    assert lib.impact_h0_estimate(ctypes.byref(state), ctypes.byref(model), None, None, 0, ctypes.byref(out))
    assert out.valid and out.is_contact
    assert out.top_hypothesis == HYP_STATIONARY_OBSTACLE
    assert out.slam_action == SLAM_UPDATE_MAP_AND_UNCERTAINTY
    assert out.impact_sector == SECTOR_FRONT
    assert out.contact_point_m[0] > 0.07

    # 2. Stationary external side strike -> moving_external_object + IMPACT_SLAM_INFLATE_UNCERTAINTY
    side_samples = _synth_rigid_body_impulse_window(
        contact_pt_m=(0.016, 0.065, 0.016),
        force_body_n=(0.0, -16.0, 0.0),
        pulse_start=18,
        pulse_len=4,
        v_pre=0.0,
        cmd_v_pre=0.0,
        mic_valid=1,
    )
    fired, _ = _push_window(lib, state, side_samples)
    assert fired
    assert lib.impact_h0_estimate(ctypes.byref(state), ctypes.byref(model), None, None, 0, ctypes.byref(out))
    assert out.valid and out.is_contact
    assert out.top_hypothesis == HYP_MOVING_EXTERNAL_OBJECT
    assert out.slam_action == SLAM_INFLATE_UNCERTAINTY
    assert out.impact_sector in (SECTOR_LEFT, SECTOR_FRONT_LEFT, SECTOR_REAR_LEFT)

    # 3. Sustained external push with silent/missing mic (mic_valid=0) ->
    #    - peak accel residual 2.0 m/s^2 is BELOW sharp impulsive threshold (3.2 m/s^2),
    #      so dual trigger MUST fire on SUSTAINED_MOMENTUM (never vetoed by missing mic!)
    #    - full H0 estimator MUST classify sustained_external_push + INFLATE_UNCERTAINTY.
    push_force_n = 2.0 * MASS_KG  # 2.0 m/s^2 < 3.2 m/s^2 impulsive threshold
    push_samples = _synth_rigid_body_impulse_window(
        contact_pt_m=(-0.068, 0.0, 0.015),
        force_body_n=(push_force_n, 0.0, 0.0),
        pulse_start=12,
        pulse_len=24,  # 120 ms sustained push
        v_pre=0.0,
        cmd_v_pre=0.0,
        mic_valid=0,
        audio_burst_scale=0.0,
    )
    fired, reasons = _push_window(lib, state, push_samples)
    assert fired
    assert TRIGGER_SUSTAINED_MOMENTUM in reasons
    mask_nomic = ImpactH0ModalityMask(1, 1, 0, 0)
    assert lib.impact_h0_estimate(
        ctypes.byref(state), ctypes.byref(model), ctypes.byref(mask_nomic), None, 0, ctypes.byref(out)
    )
    assert out.valid and out.is_contact
    assert out.top_hypothesis == HYP_SUSTAINED_EXTERNAL_PUSH
    assert out.slam_action == SLAM_INFLATE_UNCERTAINTY

    # 4. Hard braking -> internal_disturbance + IMPACT_SLAM_NONE (and quiet trigger)
    brake_samples = []
    v = 0.45
    for k in range(RING_LEN):
        cv = 0.45 if k < 14 else 0.0
        a_x = max(-5.0, (cv - v) / 0.085) if k >= 14 else 0.0
        if k >= 14:
            v = max(0.0, v + a_x * DT_S)
        brake_samples.append(
            _make_sample(
                accel=(a_x, 0.0, GRAVITY_MPS2),
                gyro=(0.0, 0.0, 0.0),
                cmd_v=cv,
                wheel_v=v,
                acoustic=(0.0005, 0.0005, 0.0005, 0.0015),
                imu_valid=1,
                encoder_valid=1,
                mic_valid=1,
            )
        )
    fired_brake, _ = _push_window(lib, state, brake_samples)
    assert not fired_brake
    assert lib.impact_h0_estimate(ctypes.byref(state), ctypes.byref(model), None, None, 0, ctypes.byref(out))
    assert out.valid
    assert not out.is_contact
    assert out.top_hypothesis == HYP_INTERNAL_DISTURBANCE
    assert out.slam_action == SLAM_NONE
    assert out.impact_sector == SECTOR_NONE

    # 5. Upward floor bump -> ground_disturbance + IMPACT_SLAM_NONE
    bump_samples = _synth_rigid_body_impulse_window(
        contact_pt_m=(0.020, 0.0, -0.025),
        force_body_n=(0.0, 0.0, 14.0),
        pulse_start=18,
        pulse_len=4,
        v_pre=0.30,
        cmd_v_pre=0.30,
        mic_valid=0,
    )
    _push_window(lib, state, bump_samples)
    assert lib.impact_h0_estimate(ctypes.byref(state), ctypes.byref(model), None, None, 0, ctypes.byref(out))
    assert out.valid
    assert not out.is_contact
    assert out.top_hypothesis == HYP_GROUND_DISTURBANCE
    assert out.slam_action == SLAM_NONE

    # 6. Masked IMU (imu_valid=0) degrades safely to non-contact + IMPACT_SLAM_NONE
    mask_noimu = ImpactH0ModalityMask(0, 1, 1, 0)
    assert lib.impact_h0_estimate(
        ctypes.byref(state), ctypes.byref(model), ctypes.byref(mask_noimu), None, 0, ctypes.byref(out)
    )
    assert out.valid
    assert not out.is_contact
    assert out.slam_action == SLAM_NONE
    assert all(out.impulse_6d[i] == 0.0 for i in range(6))


def test_c99_h0_fails_closed_on_nan_inf_and_invalid_weights(lib):
    model = ImpactH0Model()
    lib.impact_h0_default_model(ctypes.byref(model))
    state = ImpactH0State()
    out = ImpactH0EstimateOut()

    valid_samples = _synth_rigid_body_impulse_window(
        contact_pt_m=(0.108, 0.0, 0.016),
        force_body_n=(-18.0, 0.0, 0.0),
        v_pre=0.40,
        cmd_v_pre=0.40,
    )

    # 1. NaN / Inf in sensor sample -> trigger fails closed & estimate fails closed
    for bad_val in (float("nan"), float("inf"), float("-inf")):
        _push_window(lib, state, valid_samples[:20])
        bad = _make_sample(accel=(bad_val, 0.0, GRAVITY_MPS2))
        reason = ctypes.c_int(0)
        fired = lib.impact_h0_check_trigger(ctypes.byref(state), ctypes.byref(bad), None, ctypes.byref(reason))
        assert not fired
        assert reason.value == TRIGGER_INVALID

        ok = lib.impact_h0_estimate(ctypes.byref(state), ctypes.byref(model), None, None, 0, ctypes.byref(out))
        assert not ok
        assert not out.valid
        assert not out.is_contact
        assert out.slam_action == SLAM_NONE
        assert out.impact_sector == SECTOR_NONE
        assert all(out.impulse_6d[i] == 0.0 for i in range(6))

    # 2. Invalid weights: non-positive temperature, NaN weight, zero p_std -> fail closed
    _push_window(lib, state, valid_samples)
    base_w = lib.impact_h0_default_weights().contents
    for mutator in (
        lambda w: setattr(w, "temperature", 0.0),
        lambda w: setattr(w, "temperature", -1.5),
        lambda w: setattr(w, "temperature", float("nan")),
        lambda w: w.w_surface.__setitem__(0, float("inf")),
        lambda w: w.p_std.__setitem__(0, 0.0),
    ):
        bad_w = ImpactH0Weights()
        ctypes.memmove(ctypes.byref(bad_w), ctypes.byref(base_w), ctypes.sizeof(ImpactH0Weights))
        mutator(bad_w)
        bad_model = ImpactH0Model(ctypes.pointer(bad_w), model.surface_nodes, model.num_surface_nodes, 0)
        ok = lib.impact_h0_estimate(ctypes.byref(state), ctypes.byref(bad_model), None, None, 0, ctypes.byref(out))
        assert not ok
        assert not out.valid
        assert out.slam_action == SLAM_NONE
        assert all(out.hypothesis_probs[i] == 0.0 for i in range(NUM_HYPOTHESES))

    # 3. NaN in optional SLAM obstacle coordinates -> fail closed
    bad_obs = (ImpactH0SlamObstacle * 1)(ImpactH0SlamObstacle(float("nan"), 0.0))
    ok = lib.impact_h0_estimate(ctypes.byref(state), ctypes.byref(model), None, bad_obs, 1, ctypes.byref(out))
    assert not ok
    assert not out.valid
    assert out.slam_action == SLAM_NONE


def test_c99_h0_complete_footprint_and_host_timing_benchmark(lib):
    model = ImpactH0Model()
    lib.impact_h0_default_model(ctypes.byref(model))
    fp = ImpactH0Footprint()
    assert lib.impact_h0_get_footprint(ctypes.byref(model), ctypes.byref(fp))

    # Verify complete component-by-component ESP32 footprint (never just learned weights!)
    assert fp.learned_param_bytes == ctypes.sizeof(ImpactH0Weights) == 472
    assert fp.cad_surface_table_bytes == DEFAULT_SURFACE_COUNT * ctypes.sizeof(ImpactH0SurfaceNode)
    assert fp.rigid_body_const_bytes > 0
    assert fp.streaming_buffer_bytes == RING_LEN * ctypes.sizeof(ImpactH0Sample)
    assert fp.streaming_buffer_bytes < 6400  # strictly avoids 6.25 KiB raw 16 kHz PCM audio buffer
    assert fp.working_scratch_bytes > 0
    assert fp.total_const_rodata_bytes == (
        fp.learned_param_bytes + fp.cad_surface_table_bytes + fp.rigid_body_const_bytes
    )
    assert fp.total_state_ram_bytes == fp.streaming_buffer_bytes + fp.working_scratch_bytes
    assert fp.total_state_ram_bytes == ctypes.sizeof(ImpactH0State)

    assert fp.total_const_rodata_bytes < BUDGET_RODATA_BYTES
    assert fp.total_state_ram_bytes < BUDGET_STATE_RAM_BYTES

    trig_ns = lib.impact_h0_bench_trigger_ns(20000)
    est_ns = lib.impact_h0_bench_estimate_ns(ctypes.byref(model), 1000)
    timing_report = {
        "host_trigger_ns": round(trig_ns, 1),
        "host_estimate_ns": round(est_ns, 1),
        "esp32_lx6_measured": False,
        "footprint_bytes": {
            "learned_param_bytes": fp.learned_param_bytes,
            "cad_surface_table_bytes": fp.cad_surface_table_bytes,
            "rigid_body_const_bytes": fp.rigid_body_const_bytes,
            "streaming_buffer_bytes": fp.streaming_buffer_bytes,
            "working_scratch_bytes": fp.working_scratch_bytes,
            "total_const_rodata_bytes": fp.total_const_rodata_bytes,
            "total_state_ram_bytes": fp.total_state_ram_bytes,
        },
    }
    print("H0_C99_HOST_REPORT:", json.dumps(timing_report, sort_keys=True))
    assert timing_report["esp32_lx6_measured"] is False
    assert 0.0 < trig_ns < 50_000.0
    assert 0.0 < est_ns < 2_000_000.0
    assert trig_ns < est_ns


# ------------------------------------------------------------------ H0.4 & Virtual Bumper Tests


def _py_reference_h04_estimate(samples, nodes, weights, modality=None, slam_obstacles=()):
    """Pure-Python stdlib reference of H0.4 temporal-residual estimator (zero numpy deps)."""
    n = len(samples)
    latest = samples[-1]
    imu_valid = latest.imu_valid if modality is None else modality[0]
    enc_valid = latest.encoder_valid if modality is None else modality[1]
    mic_valid = latest.mic_valid if modality is None else modality[2]
    map_valid = latest.map_valid if modality is None else modality[3]

    if not imu_valid:
        hyp_probs = [0.08] * NUM_HYPOTHESES
        hyp_probs[HYP_UNKNOWN] = 1.0 - 0.08 * (NUM_HYPOTHESES - 1)
        return {
            "impulse_6d": (0.0,) * 6,
            "surface_probs": [1.0 / len(nodes)] * len(nodes),
            "hypothesis_probs": hyp_probs,
            "top_hypothesis": HYP_UNKNOWN,
            "is_contact": False,
            "slam_action": SLAM_NONE,
            "bumper_zone": SECTOR_NONE,
            "height_band": HEIGHT_NONE,
            "contact_normal_xy": (0.0, 0.0),
        }

    clip_cnt = sum(1 for sk in samples if any(abs(sk.accel_imu[ax]) >= 77.0 for ax in range(3)))
    r_imu = _clamp(1.0 - 0.45 * min((clip_cnt / n) * 5.0, 1.0), 0.35, 1.0)
    r_enc = 1.0 if enc_valid else 0.0
    r_mic = 1.0 if mic_valid else 0.0
    r_map = 1.0 if (map_valid and len(slam_obstacles) > 0) else 0.0

    pitch_lever = COM_M[2] + WHEEL_RADIUS_M
    iyy = INERTIA[1][1]
    a_pred_list, alpha_pred_list, a_res_list = [], [], []
    a_mag, score = [], []
    for k in range(n):
        sk = samples[k]
        sp = samples[max(0, k - 1)]
        sn = samples[min(n - 1, k + 1)]
        span_dt = DT_S if (k == 0 or k == n - 1) else (2.0 * DT_S)
        omega = tuple(sk.gyro[i] for i in range(3))
        a_imu = tuple(sk.accel_imu[i] for i in range(3))
        alpha_meas = tuple((sn.gyro[i] - sp.gyro[i]) / span_dt for i in range(3))
        un = _norm3(sk.up)
        u_up = tuple(sk.up[i] / un for i in range(3)) if un > 1e-6 else (0.0, 0.0, 1.0)
        grav = tuple(GRAVITY_MPS2 * u_up[i] for i in range(3))
        tang = _cross3(alpha_meas, IMU_LEVER_M)
        cent = _cross3(omega, _cross3(omega, IMU_LEVER_M))
        a_com_dyn = tuple(a_imu[i] - grav[i] - tang[i] - cent[i] for i in range(3))

        if enc_valid:
            wdv = (sn.wheel_v_mps - sp.wheel_v_mps) / span_dt
            wdw = (sn.wheel_w_rads - sp.wheel_w_rads) / span_dt
            cmd_ax = _clamp((sk.cmd_v_mps - sk.wheel_v_mps) / 0.085, -5.5, 5.5)
            cmd_aw = _clamp((sk.cmd_w_rads - sk.wheel_w_rads) / 0.070, -18.0, 18.0)
            if cmd_ax * wdv > 0.0:
                mag = min(abs(cmd_ax), max(abs(wdv), 0.75 * abs(cmd_ax)))
                ax_p = mag if cmd_ax >= 0.0 else -mag
            else:
                ax_p = 0.55 * cmd_ax
            a_p = (ax_p, sk.wheel_v_mps * sk.wheel_w_rads, 0.0)
            ap_y = _clamp(-0.22 * MASS_KG * ax_p * pitch_lever / iyy, -25.0, 25.0)
            if cmd_aw * wdw > 0.0:
                mag = min(abs(cmd_aw), max(abs(wdw), 0.75 * abs(cmd_aw)))
                ap_z = mag if cmd_aw >= 0.0 else -mag
            else:
                ap_z = 0.55 * cmd_aw
            al_p = (0.0, ap_y, ap_z)
        else:
            a_p = (0.0, 0.0, 0.0)
            al_p = (0.0, 0.0, 0.0)
        a_r = tuple(a_com_dyn[i] - a_p[i] for i in range(3))
        al_r = tuple(alpha_meas[i] - al_p[i] for i in range(3))
        a_pred_list.append(a_p)
        alpha_pred_list.append(al_p)
        a_res_list.append(a_r)
        am = _norm3(a_r)
        a_mag.append(am)
        score.append(max(am / 5.5, _norm3(al_r) / 35.0))

    peak_idx = max(range(n), key=lambda k: score[k])
    onset_floor = min(max(0.25 * score[peak_idx], 0.45), 0.75 * score[peak_idx])
    onset_idx = peak_idx
    while onset_idx > 0 and (peak_idx - (onset_idx - 1)) <= IMPACT_WINDOW_SAMPLES and score[onset_idx - 1] >= onset_floor:
        onset_idx -= 1

    half_peak = 0.5 * max(a_mag[peak_idx], 1e-6)
    li, ri = peak_idx, peak_idx
    while li > 0 and a_mag[li - 1] >= half_peak:
        li -= 1
    while ri + 1 < n and a_mag[ri + 1] >= half_peak:
        ri += 1
    pulse_ms = (ri - li) * DT_S * 1000.0 if ri > li else DT_S * 1000.0

    peak_jerk = 0.0
    for k in range(max(0, onset_idx - 1), min(n - 1, ri + 1) + 1):
        kp, kn = max(0, k - 1), min(n - 1, k + 1)
        span_dt = DT_S if (k == 0 or k == n - 1) else (2.0 * DT_S)
        da = tuple((a_res_list[kn][i] - a_res_list[kp][i]) / span_dt for i in range(3))
        peak_jerk = max(peak_jerk, _norm3(da))

    def _integrate(lo, hi):
        dv, api, gci = [0.0, 0.0, 0.0], [0.0, 0.0, 0.0], [0.0, 0.0, 0.0]
        for k in range(lo, hi + 1):
            sk = samples[k]
            wt = 0.5 * DT_S if (k == lo or k == hi) else DT_S
            om = tuple(sk.gyro[i] for i in range(3))
            ai = tuple(sk.accel_imu[i] for i in range(3))
            un = _norm3(sk.up)
            u_up = tuple(sk.up[i] / un for i in range(3)) if un > 1e-6 else (0.0, 0.0, 1.0)
            gr = tuple(GRAVITY_MPS2 * u_up[i] for i in range(3))
            ce = _cross3(om, _cross3(om, IMU_LEVER_M))
            wiw = _cross3(om, _mat3_vec(INERTIA, om))
            for i in range(3):
                dv[i] += wt * (ai[i] - gr[i] - ce[i] - a_pred_list[k][i])
                api[i] += wt * alpha_pred_list[k][i]
                gci[i] += wt * wiw[i]
        dw = tuple(samples[hi].gyro[i] - samples[lo].gyro[i] for i in range(3))
        dw_res = tuple(dw[i] - api[i] for i in range(3))
        dwd = _cross3(dw, IMU_LEVER_M)
        jj = tuple(MASS_KG * (dv[i] - dwd[i]) for i in range(3))
        idw = _mat3_vec(INERTIA, dw_res)
        ll = tuple(idw[i] + gci[i] for i in range(3))
        return jj, ll

    i0 = max(0, onset_idx - 1)
    i1 = onset_idx + IMPACT_WINDOW_SAMPLES
    if i1 >= n:
        i1 = n - 1
        i0 = min(i0, max(0, i1 - IMPACT_WINDOW_SAMPLES))
    J, L = _integrate(i0, i1)
    j_mag, l_mag, j_horiz = _norm3(J), _norm3(L), math.hypot(J[0], J[1])

    pk_a = max(range(n), key=lambda k: a_mag[k])
    hp_a = 0.5 * max(a_mag[pk_a], 1e-6)
    la, ra = pk_a, pk_a
    while la > 0 and a_mag[la - 1] >= hp_a:
        la -= 1
    while ra + 1 < n and a_mag[ra + 1] >= hp_a:
        ra += 1
    pulse_ms_sust = (ra - la) * DT_S * 1000.0 if ra > la else DT_S * 1000.0

    sust_onset = la if (onset_idx + H04_SUST_WINDOW_SAMPLES >= n and la < onset_idx) else onset_idx
    si0 = max(0, sust_onset - 1)
    si1 = min(n - 1, sust_onset + H04_SUST_WINDOW_SAMPLES)
    if si1 <= si0 and si0 + 1 < n:
        si1 = si0 + 1
    Js, Ls = _integrate(si0, si1)
    js_mag, js_horiz = _norm3(Js), math.hypot(Js[0], Js[1])

    pre_cnt = onset_idx + 1
    imp_end = min(n - 1, onset_idx + IMPACT_WINDOW_SAMPLES)
    post_start = imp_end
    post_end = min(n - 1, post_start + H04_SUST_WINDOW_SAMPLES)
    sust_end = min(n - 1, sust_onset + H04_SUST_WINDOW_SAMPLES)

    if enc_valid:
        v_pre = _median([samples[k].wheel_v_mps for k in range(pre_cnt)])
        w_pre = _median([samples[k].wheel_w_rads for k in range(pre_cnt)])
        cmd_v_pre = _median([samples[k].cmd_v_mps for k in range(pre_cnt)])
        cmd_w_pre = _median([samples[k].cmd_w_rads for k in range(pre_cnt)])
        v_post = sum(samples[k].wheel_v_mps for k in range(post_start, post_end + 1)) / (post_end - post_start + 1)
        c_lo, c_hi = max(0, onset_idx - 12), min(n - 1, onset_idx + 12)
        cmd_step_v = max(samples[k].cmd_v_mps for k in range(c_lo, c_hi + 1)) - min(samples[k].cmd_v_mps for k in range(c_lo, c_hi + 1))
        cmd_step_w = max(samples[k].cmd_w_rads for k in range(c_lo, c_hi + 1)) - min(samples[k].cmd_w_rads for k in range(c_lo, c_hi + 1))
        cs_lo = max(0, onset_idx - 16)
        cmd_step_vs = max(samples[k].cmd_v_mps for k in range(cs_lo, sust_end + 1)) - min(samples[k].cmd_v_mps for k in range(cs_lo, sust_end + 1))
        cmd_step_ws = max(samples[k].cmd_w_rads for k in range(cs_lo, sust_end + 1)) - min(samples[k].cmd_w_rads for k in range(cs_lo, sust_end + 1))
    else:
        v_pre = w_pre = cmd_v_pre = cmd_w_pre = v_post = cmd_step_v = cmd_step_w = cmd_step_vs = cmd_step_ws = 0.0

    v_pre_vec, w_pre_vec = (v_pre, 0.0, 0.0), (0.0, 0.0, w_pre)
    k_imp = 0.5 * _dot3(J, J) / MASS_KG + 0.5 * _dot3(L, _mat3_vec(INV_INERTIA, L))
    rho_k = _clamp((_dot3(v_pre_vec, J) + _dot3(w_pre_vec, L) + k_imp) / max(k_imp, 1e-9), -4.0, 4.0)
    k_sust = 0.5 * _dot3(Js, Js) / MASS_KG + 0.5 * _dot3(Ls, _mat3_vec(INV_INERTIA, Ls))
    rho_sust = _clamp((_dot3(v_pre_vec, Js) + _dot3(w_pre_vec, Ls) + k_sust) / max(k_sust, 1e-9), -2.0, 2.5)
    pre_speed = abs(v_pre) + BODY_RADIUS_M * abs(w_pre)
    is_top_like = (J[2] < -0.015) and (abs(J[2]) > 0.9 * max(j_horiz, 1e-6))
    if is_top_like or (enc_valid and pre_speed < 0.045):
        p_ext = 0.95
    elif enc_valid:
        p_ext = _sigmoid((rho_k - 0.18) / 0.24)
    else:
        p_ext = 0.35
    w_self = 1.0 - p_ext

    ac_snr, ac_h2l, ac_ratio = 0.0, 0.5, 0.0
    if mic_valid:
        pre_end = max(1, onset_idx)
        e_pre = sum(samples[k].acoustic_bands[3] for k in range(pre_end)) / pre_end
        imp_cnt = i1 - i0 + 1
        sum_low = sum(samples[k].acoustic_bands[0] for k in range(i0, i1 + 1))
        sum_high = sum(samples[k].acoustic_bands[2] for k in range(i0, i1 + 1))
        e_imp = sum(samples[k].acoustic_bands[3] for k in range(i0, i1 + 1)) / imp_cnt
        ac_snr = _clamp(10.0 * math.log10(max(e_imp, 1e-9) / max(e_pre, 1e-9)), -10.0, 40.0)
        ac_h2l = min((sum_high + 1e-9) / (sum_low + 1e-9), 3.0)
        ac_ratio = _clamp(math.log((math.sqrt(max(e_imp, 0.0)) + 1e-5) / (math.sqrt(max(e_pre, 0.0)) + 1e-5)), -2.0, 4.0)

    pre_a_mean = sum(a_mag[:pre_cnt]) / pre_cnt
    pre_a_std = math.sqrt(sum((a_mag[k] - pre_a_mean) ** 2 for k in range(pre_cnt)) / pre_cnt)
    pre_g_mean = sum(_norm3(samples[k].gyro) for k in range(pre_cnt)) / pre_cnt
    imp_a_mean = sum(a_mag[onset_idx:imp_end + 1]) / (imp_end - onset_idx + 1)
    imp_a_peak = max(a_mag[onset_idx:imp_end + 1])
    post_a_mean = sum(a_mag[post_start:post_end + 1]) / (post_end - post_start + 1)
    sust_mean_a = sum(a_mag[sust_onset:sust_end + 1]) / (sust_end - sust_onset + 1)

    if enc_valid:
        quiet_cmd = abs(cmd_v_pre) < 0.08 and abs(cmd_w_pre) < 0.25 and cmd_step_vs < 0.10 and cmd_step_ws < 0.35
        strong_cmd = cmd_step_vs >= 0.15 or cmd_step_ws >= 0.60
        uncommanded_ind = 1.0 if quiet_cmd else (-1.2 if strong_cmd else 0.15)
    else:
        uncommanded_ind = 0.25

    is_floor_bump = Js[2] > 0.0 and abs(Js[2]) > 1.25 * max(js_horiz, 1e-6)
    sust_feat = [
        min(js_mag / 0.10, 4.0),
        min(sust_mean_a / 2.8, 4.0),
        min(pulse_ms_sust / 45.0, 3.0),
        uncommanded_ind,
        -2.5 if is_floor_bump else 1.0,
        rho_sust,
    ]
    sust_mech_ok = (not is_floor_bump) and (js_mag >= 0.045) and (
        (sust_mean_a >= 1.6 and uncommanded_ind >= 0.5) if enc_valid else (sust_mean_a >= 2.0 and uncommanded_ind >= 0.20)
    )

    min_merr = 1e9
    for nd in nodes:
        r_rel = (nd.x - COM_M[0], nd.y - COM_M[1], nd.z - COM_M[2])
        lp = _cross3(r_rel, J)
        min_merr = min(min_merr, _norm3(tuple(lp[i] - L[i] for i in range(3))) / max(j_mag, 1e-6))

    phys_feat = [
        j_mag, l_mag * 100.0, a_mag[peak_idx], peak_jerk * 0.001,
        pulse_ms * 0.01, rho_k, pre_speed, cmd_step_v, cmd_step_w,
        J[2] / max(j_horiz, 0.01), (ac_snr * 0.1) if mic_valid else 0.0,
        min_merr * 100.0, 1.0 if is_top_like else 0.0,
    ]
    xpn = [(phys_feat[j] - weights.base.p_mean[j]) / weights.base.p_std[j] for j in range(PHYS_FEAT_DIM)]
    for idx_e in (5, 6, 7, 8):
        xpn[idx_e] *= r_enc
    xpn[10] *= r_mic

    imp_gyro_delta = _norm3(tuple(samples[imp_end].gyro[i] - samples[onset_idx].gyro[i] for i in range(3))) if imp_end > onset_idx else 0.0
    t_sum = [
        pre_a_mean * 0.2, pre_a_std * 0.5, pre_g_mean * 0.5, v_pre * r_enc,
        imp_a_mean * 0.1, imp_a_peak * 0.05, imp_gyro_delta * 0.5,
        _clamp(Js[2] / max(js_horiz, 0.015), -3.0, 3.0),
        post_a_mean * 0.2, _clamp(post_a_mean / max(imp_a_peak, 0.5), 0.0, 2.0),
        (v_post - v_pre) * r_enc, _clamp(js_mag / max(j_mag, 0.015), 0.0, 6.0) * 0.25,
        ac_ratio * r_mic, r_enc - 0.5,
    ]
    tn = [(t_sum[j] - weights.t_mean[j]) / weights.t_std[j] for j in range(H04_TEMPORAL_DIM)]
    hid = [math.tanh(weights.t_b1[h] + sum(tn[j] * weights.t_w1[j][h] for j in range(H04_TEMPORAL_DIM))) for h in range(H04_HIDDEN_DIM)]
    d_hyp = [0.85 * math.tanh(weights.t_b2_hyp[c] + sum(hid[h] * weights.t_w2_hyp[h][c] for h in range(H04_HIDDEN_DIM))) for c in range(NUM_HYPOTHESES)]
    d_surf = [0.35 * math.tanh(weights.t_b2_surf[s] + sum(hid[h] * weights.t_w2_surf[h][s] for h in range(H04_HIDDEN_DIM))) for s in range(SURFACE_FEAT_DIM)]

    t_base = max(weights.base.temperature, 0.15)
    avail = 0.55 * r_imu + 0.25 * r_enc + 0.15 * r_mic + 0.05 * r_map
    t_eff = max(0.15, t_base * (1.0 + weights.alpha_unc * max(0.0, 1.0 - avail)))
    hyp_logits = [
        (weights.base.b_hyp[c] + sum(weights.base.w_hyp[c][j] * xpn[j] for j in range(PHYS_FEAT_DIM)) + d_hyp[c]) / t_eff
        for c in range(NUM_HYPOTHESES)
    ]
    hyp_probs = _softmax(hyp_logits)
    p_imp_c = hyp_probs[0] + hyp_probs[1] + hyp_probs[2]
    imp_trig = (p_imp_c >= weights.contact_threshold) and (j_mag >= 0.022)
    p_sust = _sigmoid(weights.b_sust + sum(sust_feat[j] * weights.w_sust[j] for j in range(H04_SUST_DIM)))
    sust_trig = (p_sust >= weights.sust_threshold) and sust_mech_ok
    is_contact = imp_trig or sust_trig

    use_sust = sust_trig and ((not imp_trig) or (pulse_ms_sust >= 42.0 and uncommanded_ind > 0.5 and p_sust >= max(0.55, weights.sust_threshold)))
    if use_sust:
        bg = (1.0 - p_sust) / (NUM_HYPOTHESES - 1)
        ab = max(0.65, p_sust) if not imp_trig else 0.72
        hyp_probs = [
            (1.0 - ab) * hyp_probs[c] + ab * (p_sust if c == HYP_SUSTAINED_EXTERNAL_PUSH else bg)
            for c in range(NUM_HYPOTHESES)
        ]
        sp = sum(hyp_probs)
        hyp_probs = [p / sp for p in hyp_probs]

    top_hyp = max(range(NUM_HYPOTHESES), key=lambda c: hyp_probs[c])
    if not is_contact or top_hyp in (HYP_INTERNAL_DISTURBANCE, HYP_GROUND_DISTURBANCE):
        slam_action = SLAM_NONE
    elif top_hyp == HYP_STATIONARY_OBSTACLE:
        slam_action = SLAM_UPDATE_MAP_AND_UNCERTAINTY
    else:
        slam_action = SLAM_INFLATE_UNCERTAINTY

    gates = [
        r_imu * weights.w_rel[0], r_imu * weights.w_rel[0], r_imu * weights.w_rel[0],
        r_enc * weights.w_rel[1], r_enc * weights.w_rel[1],
        r_mic * weights.w_rel[2], r_map * weights.w_rel[3],
    ]
    w_surf_eff = []
    for f in range(SURFACE_FEAT_DIM):
        wb = weights.base.w_surface[f] * gates[f]
        active = 1.0 if wb > 1e-9 else 0.0
        w_surf_eff.append(_clamp(wb + d_surf[f] * active, 0.0, 6.0))
    w_surf_eff[0] = max(w_surf_eff[0], 0.85 * r_imu)

    Ja, La = (Js, Ls) if use_sust else (J, L)
    ja_mag = js_mag if use_sust else j_mag
    mom_sig = 0.014 if use_sust else 0.012
    j_hat = tuple(Ja[i] / ja_mag for i in range(3)) if ja_mag > 1e-9 else (0.0, 0.0, 0.0)
    v_scale = max(0.08, pre_speed)
    surf_logits = []
    for nd in nodes:
        pt = (nd.x, nd.y, nd.z)
        nrm = (nd.nx, nd.ny, nd.nz)
        r_rel = tuple(pt[i] - COM_M[i] for i in range(3))
        lp = _cross3(r_rel, Ja)
        merr = _norm3(tuple(lp[i] - La[i] for i in range(3))) / max(ja_mag, 1e-6)
        comp = -_dot3(nrm, j_hat)
        if not use_sust:
            vp = tuple(v_pre_vec[i] + _cross3(w_pre_vec, pt)[i] for i in range(3))
            v_app = w_self * math.tanh(_dot3(vp, nrm) / v_scale) * r_enc
            v_opp = w_self * math.tanh(-_dot3(vp, j_hat) / v_scale) * r_enc
        else:
            v_app = v_opp = 0.0
        if mic_valid:
            d_mic = _norm3(tuple(pt[i] - MIC_XYZ_M[i] for i in range(3)))
            exp_h2l = 1.6 * math.exp(-14.0 * d_mic)
            ac_term = -0.5 * (math.log((ac_h2l + 0.08) / (exp_h2l + 0.08)) / 1.8) ** 2
        else:
            ac_term = 0.0
        if r_map > 0.5:
            min_d = min([0.15] + [math.hypot(pt[0] - ox, pt[1] - oy) for ox, oy in slam_obstacles])
            slam_term = -w_self * 0.5 * (min_d / 0.030) ** 2
        else:
            slam_term = 0.0
        sf = (-0.5 * (merr / mom_sig) ** 2, -0.5 * (max(0.0, 0.15 - comp) / 0.16) ** 2, comp, v_app, v_opp, ac_term, slam_term)
        surf_logits.append(sum(sf[i] * w_surf_eff[i] for i in range(SURFACE_FEAT_DIM)))
    surf_probs = _softmax(surf_logits)

    return {
        "impulse_6d": Ja + La,
        "surface_probs": surf_probs,
        "hypothesis_probs": hyp_probs,
        "top_hypothesis": top_hyp,
        "is_contact": is_contact,
        "slam_action": slam_action,
    }


def test_c99_h04_fp32_parity_and_virtual_bumper_fields(lib):
    assert ctypes.sizeof(ImpactH04Weights) == 1812
    model_ptr = lib.impact_h04_host_default_model()
    w_def = lib.impact_h04_host_default_weights().contents
    n_nodes = ctypes.c_uint16(0)
    nodes_ptr = lib.impact_h0_default_surface_nodes(ctypes.byref(n_nodes))
    nodes = [nodes_ptr[i] for i in range(n_nodes.value)]

    # 1. Impulsive front collision (mic_valid=0 matching ESP32 bring-up)
    front_samples = _synth_rigid_body_impulse_window(
        contact_pt_m=(0.108, 0.0, 0.016),
        force_body_n=(-22.0, 0.0, 0.0),
        pulse_start=18,
        pulse_len=4,
        v_pre=0.45,
        cmd_v_pre=0.45,
        mic_valid=0,
        map_valid=0,
    )
    state = ImpactH0State()
    out = ImpactH0EstimateOut()
    fired, _ = _push_window(lib, state, front_samples)
    assert fired
    assert lib.impact_h04_estimate(ctypes.byref(state), model_ptr, None, 0, ctypes.byref(out))
    assert out.valid and out.is_contact

    ref = _py_reference_h04_estimate(front_samples, nodes, w_def)
    for i in range(6):
        assert out.impulse_6d[i] == pytest.approx(ref["impulse_6d"][i], abs=1e-4)
    for i in range(DEFAULT_SURFACE_COUNT):
        assert out.surface_probs[i] == pytest.approx(ref["surface_probs"][i], abs=1e-4)
    for i in range(NUM_HYPOTHESES):
        assert out.hypothesis_probs[i] == pytest.approx(ref["hypothesis_probs"][i], abs=1e-4)
    assert out.top_hypothesis == ref["top_hypothesis"]
    assert out.is_contact == ref["is_contact"]
    assert out.slam_action == ref["slam_action"]

    # Virtual bumper fields: bumper_zone == impact_sector, height_band in LOW/MID/TOP, unit contact_normal_xy
    assert out.bumper_zone == out.impact_sector
    assert out.bumper_zone in (SECTOR_FRONT, SECTOR_FRONT_LEFT, SECTOR_FRONT_RIGHT)
    assert out.height_band in (HEIGHT_LOW, HEIGHT_MID, HEIGHT_TOP)
    nxy_norm = math.hypot(out.contact_normal_xy[0], out.contact_normal_xy[1])
    assert nxy_norm == pytest.approx(1.0, abs=1e-4)
    assert out.contact_normal_xy[0] > 0.5  # outward +X normal on front face

    # 2. Silent sustained rear push (mic_valid=0) triggers sustained branch cleanly
    push_samples = _synth_rigid_body_impulse_window(
        contact_pt_m=(-0.068, 0.0, 0.016),
        force_body_n=(2.4 * MASS_KG, 0.0, 0.0),
        pulse_start=10,
        pulse_len=24,
        v_pre=0.0,
        cmd_v_pre=0.0,
        mic_valid=0,
        audio_burst_scale=0.0,
    )
    fired_p, _ = _push_window(lib, state, push_samples)
    assert fired_p
    assert lib.impact_h04_estimate(ctypes.byref(state), model_ptr, None, 0, ctypes.byref(out))
    ref_p = _py_reference_h04_estimate(push_samples, nodes, w_def)
    for i in range(NUM_HYPOTHESES):
        assert out.hypothesis_probs[i] == pytest.approx(ref_p["hypothesis_probs"][i], abs=1e-4)
    assert out.valid and out.is_contact
    assert out.top_hypothesis == HYP_SUSTAINED_EXTERNAL_PUSH
    assert out.slam_action == SLAM_INFLATE_UNCERTAINTY
    assert out.bumper_zone != SECTOR_NONE
    assert out.height_band != HEIGHT_NONE

    # 3. Masked IMU (imu_valid=0) -> safe conservative non-contact with NONE bumper fields
    mask_noimu = ImpactH0ModalityMask(0, 1, 0, 0)
    assert lib.impact_h04_estimate_ex(
        ctypes.byref(state), model_ptr, ctypes.byref(mask_noimu), None, 0, ctypes.byref(out)
    )
    assert out.valid and not out.is_contact
    assert out.top_hypothesis == HYP_UNKNOWN
    assert out.slam_action == SLAM_NONE
    assert out.bumper_zone == SECTOR_NONE
    assert out.height_band == HEIGHT_NONE
    assert out.contact_normal_xy[0] == 0.0 and out.contact_normal_xy[1] == 0.0


def test_c99_h04_footprint_fail_closed_and_timing(lib):
    model_ptr = lib.impact_h04_host_default_model()
    fp = ImpactH0Footprint()
    assert lib.impact_h04_get_footprint(model_ptr, ctypes.byref(fp))
    assert fp.learned_param_bytes == 1812
    assert fp.cad_surface_table_bytes == DEFAULT_SURFACE_COUNT * ctypes.sizeof(ImpactH0SurfaceNode)
    assert fp.total_const_rodata_bytes <= BUDGET_RODATA_BYTES
    assert fp.total_state_ram_bytes <= BUDGET_STATE_RAM_BYTES

    # Invalid H0.4 weights fail closed
    state = ImpactH0State()
    out = ImpactH0EstimateOut()
    samples = _synth_rigid_body_impulse_window(
        contact_pt_m=(0.108, 0.0, 0.016), force_body_n=(-20.0, 0.0, 0.0), v_pre=0.4, cmd_v_pre=0.4, mic_valid=0
    )
    _push_window(lib, state, samples)
    w_def = lib.impact_h04_host_default_weights().contents
    for mut in (
        lambda w: setattr(w, "contact_threshold", 0.0),
        lambda w: setattr(w, "sust_threshold", 1.0),
        lambda w: w.t_std.__setitem__(0, 0.0),
        lambda w: setattr(w, "alpha_unc", -0.5),
    ):
        bad_w = ImpactH04Weights()
        ctypes.memmove(ctypes.byref(bad_w), ctypes.byref(w_def), ctypes.sizeof(ImpactH04Weights))
        mut(bad_w)
        bad_model = ImpactH04Model(
            ctypes.pointer(bad_w), model_ptr.contents.surface_nodes, model_ptr.contents.num_surface_nodes, 0
        )
        ok = lib.impact_h04_estimate(ctypes.byref(state), ctypes.byref(bad_model), None, 0, ctypes.byref(out))
        assert not ok and not out.valid and not out.is_contact
        assert out.bumper_zone == SECTOR_NONE and out.height_band == HEIGHT_NONE

    h04_ns = lib.impact_h04_bench_estimate_ns(model_ptr, 500)
    assert 0.0 < h04_ns < 4_000_000.0


def test_c99_h04_parity_with_python_estimator_when_numpy_available(lib):
    np = pytest.importorskip("numpy")
    from openmbot.impact_h0_variants import H0TemporalResidualEstimator
    from scripts.export_impact_h04_weights import _generate_synthetic_trials, extract_h04_weight_dict

    trials = _generate_synthetic_trials(30, seed=42)
    est = H0TemporalResidualEstimator(use_slam_prior=False, seed=42).fit(trials[:22], val_trials=trials[22:])
    wd = extract_h04_weight_dict(est)

    # Load fitted Python H0.4 weights directly into C ImpactH04Weights
    cw = ImpactH04Weights()
    for j in range(PHYS_FEAT_DIM):
        cw.base.p_mean[j] = wd["p_mean"][j]
        cw.base.p_std[j] = wd["p_std"][j]
    for c in range(NUM_HYPOTHESES):
        cw.base.b_hyp[c] = wd["b_hyp"][c]
        for j in range(PHYS_FEAT_DIM):
            cw.base.w_hyp[c][j] = wd["w_hyp"][c][j]
    for s in range(SURFACE_FEAT_DIM):
        cw.base.w_surface[s] = wd["w_surface"][s]
    cw.base.temperature = wd["temperature"]
    for i in range(H04_SUST_DIM):
        cw.w_sust[i] = wd["w_sust"][i]
    cw.b_sust = wd["b_sust"]
    for i in range(4):
        cw.w_rel[i] = wd["w_rel"][i]
    cw.alpha_unc = wd["alpha_unc"]
    for j in range(H04_TEMPORAL_DIM):
        cw.t_mean[j] = wd["t_mean"][j]
        cw.t_std[j] = wd["t_std"][j]
        for h in range(H04_HIDDEN_DIM):
            cw.t_w1[j][h] = wd["t_w1"][j][h]
    for h in range(H04_HIDDEN_DIM):
        cw.t_b1[h] = wd["t_b1"][h]
        for c in range(NUM_HYPOTHESES):
            cw.t_w2_hyp[h][c] = wd["t_w2_hyp"][h][c]
        for s in range(SURFACE_FEAT_DIM):
            cw.t_w2_surf[h][s] = wd["t_w2_surf"][h][s]
    for c in range(NUM_HYPOTHESES):
        cw.t_b2_hyp[c] = wd["t_b2_hyp"][c]
    for s in range(SURFACE_FEAT_DIM):
        cw.t_b2_surf[s] = wd["t_b2_surf"][s]
    cw.contact_threshold = wd["contact_threshold"]
    cw.sust_threshold = wd["sust_threshold"]

    n_nodes = ctypes.c_uint16(0)
    nodes_ptr = lib.impact_h0_default_surface_nodes(ctypes.byref(n_nodes))
    c_model = ImpactH04Model(ctypes.pointer(cw), nodes_ptr, n_nodes.value, 0)

    # Evaluate an impulsive front collision in both C99 and Python H0TemporalResidualEstimator
    samples = _synth_rigid_body_impulse_window(
        contact_pt_m=(0.108, 0.0, 0.016),
        force_body_n=(-20.0, 0.0, 0.0),
        pulse_start=18,
        pulse_len=4,
        v_pre=0.40,
        cmd_v_pre=0.40,
        mic_valid=0,
    )
    state = ImpactH0State()
    out = ImpactH0EstimateOut()
    _push_window(lib, state, samples)
    assert lib.impact_h04_estimate(ctypes.byref(state), ctypes.byref(c_model), None, 0, ctypes.byref(out))

    trial_py = {
        "t_s": np.arange(RING_LEN, dtype=np.float64) * DT_S,
        "accel_imu": np.array([[s.accel_imu[i] for i in range(3)] for s in samples], dtype=np.float64),
        "gyro": np.array([[s.gyro[i] for i in range(3)] for s in samples], dtype=np.float64),
        "up": np.array([[s.up[i] for i in range(3)] for s in samples], dtype=np.float64),
        "cmd_v_m_s": np.array([s.cmd_v_mps for s in samples], dtype=np.float64),
        "cmd_w_rad_s": np.array([s.cmd_w_rads for s in samples], dtype=np.float64),
        "wheel_v_m_s": np.array([s.wheel_v_mps for s in samples], dtype=np.float64),
        "wheel_w_rad_s": np.array([s.wheel_w_rads for s in samples], dtype=np.float64),
        "audio": None,
    }
    py_pred = est.predict(trial_py, mic_valid=False)
    hyp_names = (
        "stationary_obstacle",
        "moving_external_object",
        "sustained_external_push",
        "ground_disturbance",
        "internal_disturbance",
        "unknown",
    )
    assert out.valid
    assert out.is_contact == py_pred["is_contact"]
    assert hyp_names[out.top_hypothesis] == py_pred["top_hypothesis"]
    for i, name in enumerate(hyp_names):
        assert out.hypothesis_probs[i] == pytest.approx(py_pred["hypothesis_probabilities"][name], abs=1e-4)
