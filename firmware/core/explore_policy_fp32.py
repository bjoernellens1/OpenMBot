# OpenMBot compact FP32 active-exploration policy module (MicroPython + CPython compatible, zero NumPy).
# Runs strictly INSIDE the deterministic overhang/caster-drop safety shield and room-first doorway gate
# of SafeActiveExplorer (firmware/core/explore.py).
#
# Three composable, ablatable FP32 sub-policies (all inputs from stock sensors + on-device maps only):
#   1. FrontierScorerFP32 (NBV):   10 features -> scalar priority score per candidate frontier cluster
#   2. SweepTriggerFP32:            6 features -> (trigger_logit, sweep_arc_frac in [0.35, 1.0])
#   3. LocalManeuverFP32:          12 features -> bounded (v_frac in [0, 1], w_norm in [-1, 1]) inside v_cap

import math

NBV_IN = 10
SWEEP_IN = 6
LOCAL_IN = 12
ESCAPE_IN = 10


def _tanh(x):
    if x > 12.0:
        return 1.0
    if x < -12.0:
        return -1.0
    return math.tanh(x)


def _sigmoid(x):
    if x > 12.0:
        return 1.0
    if x < -12.0:
        return 0.0
    return 1.0 / (1.0 + math.exp(-x))


class TinyMLPFP32:
    """Zero-dependency FP32 MLP (supports linear when hidden=0, or 1 hidden tanh layer)."""

    __slots__ = ("n_in", "n_hid", "n_out", "w1", "b1", "w2", "b2")

    def __init__(self, n_in, n_hid, n_out, params=None):
        self.n_in = int(n_in)
        self.n_hid = int(n_hid)
        self.n_out = int(n_out)
        n_p = self.param_count()
        if params is None:
            params = [0.0] * n_p
        if len(params) != n_p:
            raise ValueError("Expected %d params, got %d" % (n_p, len(params)))
        self.set_params(params)

    def param_count(self):
        if self.n_hid <= 0:
            return self.n_in * self.n_out + self.n_out
        return self.n_in * self.n_hid + self.n_hid + self.n_hid * self.n_out + self.n_out

    def set_params(self, params):
        p = [float(v) for v in params]
        if self.n_hid <= 0:
            n1 = self.n_in * self.n_out
            self.w1 = tuple(p[:n1])
            self.b1 = tuple(p[n1:n1 + self.n_out])
            self.w2 = ()
            self.b2 = ()
            return
        idx = 0
        n_w1 = self.n_in * self.n_hid
        self.w1 = tuple(p[idx:idx + n_w1])
        idx += n_w1
        self.b1 = tuple(p[idx:idx + self.n_hid])
        idx += self.n_hid
        n_w2 = self.n_hid * self.n_out
        self.w2 = tuple(p[idx:idx + n_w2])
        idx += n_w2
        self.b2 = tuple(p[idx:idx + self.n_out])

    def get_params(self):
        if self.n_hid <= 0:
            return list(self.w1) + list(self.b1)
        return list(self.w1) + list(self.b1) + list(self.w2) + list(self.b2)

    def forward(self, x):
        n_in = self.n_in
        n_hid = self.n_hid
        n_out = self.n_out
        w1 = self.w1
        b1 = self.b1
        if n_hid <= 0:
            out = [0.0] * n_out
            for o in range(n_out):
                acc = b1[o]
                base = o * n_in
                for i in range(n_in):
                    acc += w1[base + i] * x[i]
                out[o] = acc
            return out
        hid = [0.0] * n_hid
        for h in range(n_hid):
            acc = b1[h]
            base = h * n_in
            for i in range(n_in):
                acc += w1[base + i] * x[i]
            hid[h] = _tanh(acc)
        w2 = self.w2
        b2 = self.b2
        out = [0.0] * n_out
        for o in range(n_out):
            acc = b2[o]
            base = o * n_hid
            for h in range(n_hid):
                acc += w2[base + h] * hid[h]
            out[o] = acc
        return out


class ExplorePolicyFP32:
    """Compact FP32 exploration policy bundle (NBV frontier scorer + sweep trigger + local maneuver)."""

    def __init__(self, nbv_hid=0, sweep_hid=0, local_hid=0,
                 enable_nbv=True, enable_sweep=True, enable_local=False,
                 nbv_params=None, sweep_params=None, local_params=None, name="custom"):
        self.name = str(name)
        self.enable_nbv = bool(enable_nbv)
        self.enable_sweep = bool(enable_sweep)
        self.enable_local = bool(enable_local)
        self.nbv = TinyMLPFP32(NBV_IN, nbv_hid, 1, nbv_params) if self.enable_nbv else None
        self.sweep = TinyMLPFP32(SWEEP_IN, sweep_hid, 2, sweep_params) if self.enable_sweep else None
        self.local = TinyMLPFP32(LOCAL_IN, local_hid, 2, local_params) if self.enable_local else None

    def param_count(self):
        n = 0
        if self.nbv is not None:
            n += self.nbv.param_count()
        if self.sweep is not None:
            n += self.sweep.param_count()
        if self.local is not None:
            n += self.local.param_count()
        return n

    def memory_bytes(self):
        return self.param_count() * 4  # FP32 bytes

    def get_flat_params(self):
        out = []
        if self.nbv is not None:
            out.extend(self.nbv.get_params())
        if self.sweep is not None:
            out.extend(self.sweep.get_params())
        if self.local is not None:
            out.extend(self.local.get_params())
        return out

    def set_flat_params(self, flat):
        idx = 0
        if self.nbv is not None:
            n = self.nbv.param_count()
            self.nbv.set_params(flat[idx:idx + n])
            idx += n
        if self.sweep is not None:
            n = self.sweep.param_count()
            self.sweep.set_params(flat[idx:idx + n])
            idx += n
        if self.local is not None:
            n = self.local.param_count()
            self.local.set_params(flat[idx:idx + n])
            idx += n
        if idx != len(flat):
            raise ValueError("Expected %d total params, got %d" % (idx, len(flat)))

    def score_frontier(self, feats):
        """Return scalar priority score for a candidate frontier cluster."""
        return self.nbv.forward(feats)[0]

    def decide_sweep(self, feats):
        """Return (should_sweep_bool, sweep_arc_rad in [2.1, 6.45])."""
        out = self.sweep.forward(feats)
        should = out[0] > 0.0
        # Sweep arc ranges from ~120 deg (fast partial scan) up to 370 deg (full 360 + overlap)
        arc_frac = _sigmoid(out[1])
        arc_rad = 2.10 + arc_frac * (2.0 * math.pi + 0.15 - 2.10)
        return should, arc_rad

    def compute_local_cmd(self, feats, v_cap, w_turn):
        """Return safety-bounded (v_mps, w_rps) from 12 local features; v is strictly in [0, v_cap]."""
        out = self.local.forward(feats)
        v_frac = _sigmoid(out[0])
        w_norm = _tanh(out[1])
        return v_cap * v_frac, w_turn * w_norm

    def to_dict(self):
        return {
            "name": self.name,
            "enable_nbv": self.enable_nbv,
            "enable_sweep": self.enable_sweep,
            "enable_local": self.enable_local,
            "nbv_hid": self.nbv.n_hid if self.nbv else 0,
            "sweep_hid": self.sweep.n_hid if self.sweep else 0,
            "local_hid": self.local.n_hid if self.local else 0,
            "params": [round(float(v), 6) for v in self.get_flat_params()],
            "param_count": self.param_count(),
            "fp32_bytes": self.memory_bytes(),
        }

    @classmethod
    def from_dict(cls, d):
        pol = cls(
            nbv_hid=d.get("nbv_hid", 0),
            sweep_hid=d.get("sweep_hid", 0),
            local_hid=d.get("local_hid", 0),
            enable_nbv=d.get("enable_nbv", True),
            enable_sweep=d.get("enable_sweep", True),
            enable_local=d.get("enable_local", False),
            name=d.get("name", "loaded"),
        )
        if "params" in d and d["params"]:
            pol.set_flat_params(d["params"])
        return pol


class EscapePolicyFP32:
    """Compact FP32 closed-loop escape policy for PHASE_AVOID (strictly inside v_cautious & overhang shield)."""

    def __init__(self, n_hid=0, params=None, name="escape_custom"):
        self.name = str(name)
        self.net = TinyMLPFP32(ESCAPE_IN, n_hid, 2, params)

    def param_count(self):
        return self.net.param_count()

    def memory_bytes(self):
        return self.param_count() * 4

    def get_params(self):
        return self.net.get_params()

    def set_params(self, p):
        self.net.set_params(p)

    def compute_cmd(self, feats, v_rev_max=0.14, v_fwd_max=0.075, w_max=1.35):
        """Return bounded (v_mps, w_rps) with v in [-v_rev_max, +v_fwd_max] and w in [-w_max, +w_max]."""
        out = self.net.forward(feats)
        u_v = _tanh(out[0])
        v = (v_fwd_max * u_v) if u_v >= 0.0 else (v_rev_max * u_v)
        w = w_max * _tanh(out[1])
        return v, w

    def to_dict(self):
        return {
            "name": self.name,
            "n_hid": self.net.n_hid,
            "params": [round(float(v), 6) for v in self.get_params()],
            "param_count": self.param_count(),
            "fp32_bytes": self.memory_bytes(),
        }

    @classmethod
    def from_dict(cls, d):
        return cls(n_hid=d.get("n_hid", 0), params=d.get("params"), name=d.get("name", "loaded"))


def default_distilled_escape_policy():
    """Return MuJoCo-distilled closed-loop trap escape policy: S1_tiny_6h (80 FP32 params = 320 bytes).

    Validated across 20 train + 15 disjoint unseen tight traps + 5 dt=0.001 s traps (docs/ESCAPE-POLICY.md):
      - Held-out escape rate: 80.0% (12/15) vs fixed PHASE_AVOID 0.0% (0/15), 0 falls on cliff-adjacent traps.
      - dt=0.001 s check: 80.0% vs 0.0%, mean escape time 3.64 s, 0 falls.
    """
    params = [
        -0.228214, -0.539813, -0.019865, 0.352012, -0.391945, -0.347040, -0.788167, -0.770942,
        0.272972, 0.329429, -0.729117, 0.356808, 0.173042, -0.867464, 0.181975, 0.418526,
        0.723451, -0.722882, 0.181840, 0.592476, 0.232426, -0.416607, -0.646912, 0.159756,
        -0.578315, -0.651895, -0.942804, 1.145100, -0.052865, 0.392787, -0.340770, 0.576672,
        -0.870716, -0.883421, 0.443261, 0.400949, 0.713993, 0.483410, -0.096781, -0.439470,
        1.094496, -0.565923, -0.362964, 1.086801, 0.540006, -0.168505, -1.055521, -0.159766,
        0.112023, -0.535659, 0.203825, -0.552041, 0.144725, -0.198041, -0.422278, -0.315569,
        -0.473147, -0.611381, -0.156534, 0.166331, -0.310398, 0.203551, -0.480616, 0.204460,
        0.365755, -0.022331, 1.011083, -0.918637, 0.754168, -0.763979, 1.528304, 0.952831,
        -0.102593, -0.248204, -0.344643, 0.409872, 0.834661, -0.192103, -0.524929, -0.085677,
    ]
    return EscapePolicyFP32(n_hid=6, params=params, name="S1_escape_tiny_6h")


def e1_linear_25p_policy():
    """Return the prior 25-param (100 B) linear NBV+Sweep policy (E1_linear_25p) for ablations."""
    nbv_p = [
        -0.715134,  # dist_m / 2.5
        -0.181092,  # |heading_err| / pi
        +1.180651,  # sqrt(cluster_size) / 6
        +0.254784,  # unknown density in 5x5 neighborhood
        -0.470288,  # proximity to known CELL_HAZARD / cliff
        +0.133128,  # corner / doorway-jamb proximity (2 cm parallax)
        -0.420105,  # free-space fraction (prefers tighter unknown edges)
        +0.259822,  # small nearby pocket closure bonus
        -0.179087,  # cos(rel_ang)
        -0.235312,  # room progress
        -0.054621,  # bias
    ]
    sweep_p = [
        # Row 0: active sweep trigger logit (6 weights)
        +1.236471, +1.715418, +0.212239, +1.253104, -0.039412, +0.750189,
        # Row 1: dynamic sweep arc logit in [120 deg .. 370 deg] (6 weights)
        +0.850611, +1.077482, +0.031584, +1.175592, -0.420813, -0.554608,
        # Biases: [trigger_bias, arc_bias]
        -1.028291, +0.288394,
    ]
    return ExplorePolicyFP32(
        nbv_hid=0, sweep_hid=0, local_hid=0,
        enable_nbv=True, enable_sweep=True, enable_local=False,
        nbv_params=nbv_p, sweep_params=sweep_p, name="E1_linear_25p",
    )


def default_distilled_explore_policy():
    """Return the procedural MuJoCo-validated compact FP32 winner: E2_proc_tiny_140p (140 params = 560 bytes).

    Evolved and distilled across 32 procedural multi-room training worlds and validated on 15 disjoint
    unseen procedural held-out worlds (linear, L-shaped, T-branch; 0.46-0.62 m doorways; balconies &
    stairwell cutouts; 2-5 cylinder chair/table legs) + dt=0.001 s convergence + original H1..H5 suite
    (docs/EXPLORE-POLICY.md):
      - 15 unseen procedural worlds: score 242.67 vs E0 229.83 & E1_linear_25p 158.38 (1/15 falls),
        total cov 63.6%, R1@exit 98.8%, 0/15 falls, 0 hazard re-entries, max nose dip 0.2 deg.
      - Original H1..H5 held-out: score 238.50 vs E1_linear_25p 234.92, cov 63.0%, R1@exit 97.2%,
        t_R1_85% 8.0 s vs 13.9 s, 0/5 falls.
      - dt=0.001 s check (3 unseen procedural worlds): 0/3 falls, 0 re-entries, R1@exit 96.1%, dip 0.11 deg.
    """
    nbv_p = [
        -0.182889, -0.158617, 0.301493, 0.124517, -0.174714, -0.036012, -0.138990, -0.036932, 0.126568, -0.185444,
        -0.383900, 0.090937, 0.640250, 0.148397, -0.277436, 0.232327, -0.244720, 0.034459, -0.229322, 0.116588,
        -0.311521, -0.002650, 0.281444, 0.056297, -0.187410, -0.161261, -0.276293, 0.100452, 0.017203, -0.003123,
        0.284523, 0.138458, -0.800884, -0.517261, 0.224056, -0.057210, 0.255854, -0.130328, -0.008620, -0.096052,
        -0.013167, 0.141859, -0.180045, 0.165571,
        0.134683, 0.389417, 0.334473, -0.699184,
        0.130907,
    ]
    sweep_p = [
        -0.493161, -0.487467, 0.015062, -0.104399, 0.022197, -0.243871,
        0.922376, 1.270703, -0.094371, 0.057838, -0.498540, 0.615951,
        0.538255, 0.544128, -0.112647, -0.040001, -0.658681, -0.564746,
        -0.074989, -0.721654, 0.441457,
        -0.793777, 1.534271, -0.291700,
        -0.286169, 0.366689, 1.302907,
        -0.321835, 0.154376,
    ]
    local_p = [
        0.013356, -4.281634, 1.035876, -0.502610, -0.024673, -0.139057, -0.208472, 0.249165, 0.047522, -0.237585, -0.162856, 0.040143,
        -0.316023, -4.665216, -1.017546, 0.014194, -0.051864, 0.143354, -0.319426, -0.317770, -0.133622, -0.315780, -0.305231, -0.144593,
        -1.068228, 0.166278, -2.486634, 0.049016, 0.357592, -0.356758, 0.607824, -0.186336, 0.333051, 0.176568, -0.001208, 0.430514,
        0.724569, -0.189507, 2.211842, -0.044596, -0.221391, -0.601628, 0.581067, -0.202642, -0.173510, 0.141107, -0.154452, -0.097723,
        1.275176, -0.840114, 3.360772, -3.157951,
        2.046565, -2.456608, -1.537073, 1.175985,
        -0.905405, -1.089739, -1.090374, -1.336833,
        -1.021138, 0.024759,
    ]
    return ExplorePolicyFP32(
        nbv_hid=4, sweep_hid=3, local_hid=4,
        enable_nbv=True, enable_sweep=True, enable_local=True,
        nbv_params=nbv_p, sweep_params=sweep_p, local_params=local_p,
        name="E2_proc_tiny_140p",
    )


def classical_warm_start_linear():
    """Return a clean linear NBV+Sweep policy initialized close to the hand-tuned E0 heuristic."""
    # NBV weights: [-dist, -heading_err, +size, +unk_density, -near_hazard, +corner_jamb, +clearance, +pocket_close, +heading_cos, 0, bias]
    nbv_p = [-1.40, -0.55, 1.15, 0.45, -0.35, 0.25, 0.30, 0.55, 0.20, 0.0, 0.0]
    # Sweep weights: trigger when dist_since_sweep & local unknown are high; arc_logit around +0.5 (~290 deg)
    sweep_p = [
        # row 0: trigger logit (6 weights)
        1.40, 0.90, -0.20, 0.80, 0.20, 0.40,
        # row 1: arc logit (6 weights)
        0.20, 0.80, 0.10, 1.20, -0.20, 0.10,
        # biases (2): trigger bias = -1.65 (only triggers when dist/unk/doorway high), arc bias = 0.2
        -1.65, 0.20,
    ]
    return ExplorePolicyFP32(
        nbv_hid=0, sweep_hid=0, local_hid=0,
        enable_nbv=True, enable_sweep=True, enable_local=False,
        nbv_params=nbv_p, sweep_params=sweep_p, name="E1_warm_linear",
    )
