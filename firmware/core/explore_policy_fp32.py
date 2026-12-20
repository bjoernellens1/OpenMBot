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


def default_distilled_explore_policy():
    """Return the MuJoCo-validated compact FP32 winner: E1_linear_25p (25 FP32 params = 100 bytes).

    Selected across ~4,500 3D rigid-body MuJoCo multi-room overhang episodes (8 train + 15 multi-seed
    disjoint held-out episodes + dt=0.001 s convergence; docs/EXPLORE-POLICY.md):
      - Held-out (15 ep): score 228.43 vs E0 214.89 (+13.5), cov 57.4% vs 52.2%, R1@exit 95.8%,
        t_R1_85% 12.1 s vs 20.4 s (41% faster), 0/15 falls, max nose dip 0.1 deg.
    """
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
