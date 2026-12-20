"""Versioned inflatable-ball calibration profiles with explicit parameter provenance."""

from dataclasses import asdict, dataclass, field
import json
import math
from pathlib import Path


PROVENANCE_TAGS = ("measured", "fitted", "assumed")


@dataclass(frozen=True)
class ProvenanceField:
    value: float
    provenance: str = "assumed"
    note: str = ""

    def __post_init__(self):
        if not math.isfinite(self.value):
            raise ValueError(f"Calibration value must be finite, got {self.value!r}")
        if self.provenance not in PROVENANCE_TAGS:
            raise ValueError(f"Provenance must be one of {PROVENANCE_TAGS}, got {self.provenance!r}")


@dataclass(frozen=True)
class ModalParameters:
    """5-mode coupled membrane parameters M*qdd + C*qd + K*q = B*F.

    Mode order: [heave, roll, pitch, global_flattening, local_recovery].
    All stiffness/damping matrices are stored as symmetric 5x5 lists.
    """

    masses: tuple[float, float, float, float, float]
    stiffness_diag: tuple[float, float, float, float, float]
    damping_diag: tuple[float, float, float, float, float]
    heave_roll_coupling: float = 0.0
    heave_pitch_coupling: float = 0.0
    roll_pitch_coupling: float = 0.0
    heave_flat_coupling: float = 0.0
    recovery_tau_s: float = 0.045
    provenance: str = "assumed"

    def __post_init__(self):
        if any(not math.isfinite(v) or v <= 0.0 for v in self.masses):
            raise ValueError("Modal masses must be finite and positive")
        if any(not math.isfinite(v) or v <= 0.0 for v in self.stiffness_diag):
            raise ValueError("Modal diagonal stiffness values must be finite and positive")
        if any(not math.isfinite(v) or v < 0.0 for v in self.damping_diag):
            raise ValueError("Modal diagonal damping values must be finite and nonnegative")
        if not math.isfinite(self.recovery_tau_s) or self.recovery_tau_s <= 0.0:
            raise ValueError("Local recovery time constant must be finite and positive")
        if self.provenance not in PROVENANCE_TAGS:
            raise ValueError(f"Invalid provenance tag: {self.provenance!r}")


@dataclass(frozen=True)
class BallCalibrationProfile:
    """Complete physical calibration profile for an inflatable gym ball."""

    name: str
    inflation_state: str
    diameter_mm: float
    mass_kg: float
    inertia_factor: float
    pressure_gauge_pa: ProvenanceField
    gamma_polytropic: ProvenanceField
    k1_floor_n_m: ProvenanceField
    k3_floor_n_m3: ProvenanceField
    c_floor_ns_m: ProvenanceField
    tire_solref: tuple[float, float]
    caster_solref: tuple[float, float]
    floor_solref: tuple[float, float]
    tire_friction: float = 0.70
    caster_friction: float = 0.40
    ground_friction: float = 0.70
    ellipticity_ratio: ProvenanceField = field(
        default_factory=lambda: ProvenanceField(0.012, "assumed", "provisional PVC asphericity")
    )
    rib_amplitude_m: ProvenanceField = field(
        default_factory=lambda: ProvenanceField(0.0012, "assumed", "provisional circumferential rib height")
    )
    rib_count: int = 24
    valve_mass_offset_m: ProvenanceField = field(
        default_factory=lambda: ProvenanceField(0.0025, "assumed", "provisional valve CoM offset")
    )
    modal: ModalParameters = field(
        default_factory=lambda: ModalParameters(
            masses=(0.12, 0.09, 0.09, 0.25, 0.12),
            stiffness_diag=(1350.0, 1100.0, 1250.0, 1750.0, 920.0),
            damping_diag=(12.0, 9.5, 10.5, 16.0, 14.0),
            heave_roll_coupling=180.0,
            heave_pitch_coupling=210.0,
            roll_pitch_coupling=60.0,
            heave_flat_coupling=-320.0,
            recovery_tau_s=0.045,
            provenance="assumed",
        )
    )
    notes: str = ""

    def to_dict(self):
        return asdict(self)

    def save(self, path: Path):
        path = Path(path)
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(json.dumps(self.to_dict(), indent=2, allow_nan=False) + "\n")

    @classmethod
    def from_dict(cls, raw: dict):
        def _pf(entry):
            return ProvenanceField(**entry) if isinstance(entry, dict) else entry

        modal_raw = raw["modal"]
        modal = ModalParameters(
            masses=tuple(modal_raw["masses"]),
            stiffness_diag=tuple(modal_raw["stiffness_diag"]),
            damping_diag=tuple(modal_raw["damping_diag"]),
            heave_roll_coupling=float(modal_raw.get("heave_roll_coupling", 0.0)),
            heave_pitch_coupling=float(modal_raw.get("heave_pitch_coupling", 0.0)),
            roll_pitch_coupling=float(modal_raw.get("roll_pitch_coupling", 0.0)),
            heave_flat_coupling=float(modal_raw.get("heave_flat_coupling", 0.0)),
            recovery_tau_s=float(modal_raw.get("recovery_tau_s", 0.045)),
            provenance=modal_raw.get("provenance", "assumed"),
        )
        return cls(
            name=raw["name"],
            inflation_state=raw["inflation_state"],
            diameter_mm=float(raw["diameter_mm"]),
            mass_kg=float(raw["mass_kg"]),
            inertia_factor=float(raw["inertia_factor"]),
            pressure_gauge_pa=_pf(raw["pressure_gauge_pa"]),
            gamma_polytropic=_pf(raw["gamma_polytropic"]),
            k1_floor_n_m=_pf(raw["k1_floor_n_m"]),
            k3_floor_n_m3=_pf(raw["k3_floor_n_m3"]),
            c_floor_ns_m=_pf(raw["c_floor_ns_m"]),
            tire_solref=tuple(raw["tire_solref"]),
            caster_solref=tuple(raw["caster_solref"]),
            floor_solref=tuple(raw["floor_solref"]),
            tire_friction=float(raw.get("tire_friction", 0.70)),
            caster_friction=float(raw.get("caster_friction", 0.40)),
            ground_friction=float(raw.get("ground_friction", 0.70)),
            ellipticity_ratio=_pf(raw["ellipticity_ratio"]),
            rib_amplitude_m=_pf(raw["rib_amplitude_m"]),
            rib_count=int(raw.get("rib_count", 24)),
            valve_mass_offset_m=_pf(raw["valve_mass_offset_m"]),
            modal=modal,
            notes=raw.get("notes", ""),
        )

    @classmethod
    def load(cls, path: Path):
        return cls.from_dict(json.loads(Path(path).read_text()))


def provisional_profiles() -> dict[str, BallCalibrationProfile]:
    """Return provisional 600 mm soft/nominal/firm profiles clearly marked as assumed."""
    return {
        "soft": BallCalibrationProfile(
            name="gym600_soft_provisional",
            inflation_state="soft",
            diameter_mm=600.0,
            mass_kg=1.45,
            inertia_factor=2.0 / 3.0,
            pressure_gauge_pa=ProvenanceField(1800.0, "assumed", "low-inflation provisional estimate"),
            gamma_polytropic=ProvenanceField(1.15, "assumed", "near-isothermal slow deformation"),
            k1_floor_n_m=ProvenanceField(680.0, "assumed", "provisional soft floor stiffness"),
            k3_floor_n_m3=ProvenanceField(2.8e5, "assumed", "progressive stiffening under deep sag"),
            c_floor_ns_m=ProvenanceField(10.5, "assumed", "provisional PVC + air floor damping"),
            tire_solref=(-650.0, -9.5),
            caster_solref=(-520.0, -8.0),
            floor_solref=(-680.0, -10.5),
            modal=ModalParameters(
                masses=(0.14, 0.10, 0.10, 0.28, 0.14),
                stiffness_diag=(720.0, 620.0, 700.0, 950.0, 520.0),
                damping_diag=(9.0, 7.5, 8.0, 12.0, 11.0),
                heave_roll_coupling=120.0,
                heave_pitch_coupling=140.0,
                roll_pitch_coupling=40.0,
                heave_flat_coupling=-220.0,
                recovery_tau_s=0.065,
                provenance="assumed",
            ),
            notes="Provisional assumed soft 600 mm profile pending P0 bench captures.",
        ),
        "nominal": BallCalibrationProfile(
            name="gym600_nominal_provisional",
            inflation_state="nominal",
            diameter_mm=600.0,
            mass_kg=1.45,
            inertia_factor=2.0 / 3.0,
            pressure_gauge_pa=ProvenanceField(3200.0, "assumed", "nominal gym-ball gauge pressure"),
            gamma_polytropic=ProvenanceField(1.22, "assumed", "intermediate thermal timescale"),
            k1_floor_n_m=ProvenanceField(1250.0, "assumed", "provisional nominal floor stiffness (~8 Hz range)"),
            k3_floor_n_m3=ProvenanceField(4.5e5, "assumed", "progressive stiffening"),
            c_floor_ns_m=ProvenanceField(14.0, "assumed", "provisional nominal floor damping"),
            tire_solref=(-1150.0, -13.0),
            caster_solref=(-900.0, -10.5),
            floor_solref=(-1250.0, -14.0),
            modal=ModalParameters(
                masses=(0.12, 0.09, 0.09, 0.25, 0.12),
                stiffness_diag=(1350.0, 1100.0, 1250.0, 1750.0, 920.0),
                damping_diag=(12.0, 9.5, 10.5, 16.0, 14.0),
                heave_roll_coupling=180.0,
                heave_pitch_coupling=210.0,
                roll_pitch_coupling=60.0,
                heave_flat_coupling=-320.0,
                recovery_tau_s=0.045,
                provenance="assumed",
            ),
            notes="Provisional assumed nominal 600 mm profile pending P0 bench captures.",
        ),
        "firm": BallCalibrationProfile(
            name="gym600_firm_provisional",
            inflation_state="firm",
            diameter_mm=600.0,
            mass_kg=1.45,
            inertia_factor=2.0 / 3.0,
            pressure_gauge_pa=ProvenanceField(5200.0, "assumed", "firm gym-ball gauge pressure"),
            gamma_polytropic=ProvenanceField(1.30, "assumed", "faster near-adiabatic compression"),
            k1_floor_n_m=ProvenanceField(2250.0, "assumed", "provisional firm floor stiffness (~10-11 Hz range)"),
            k3_floor_n_m3=ProvenanceField(7.2e5, "assumed", "progressive stiffening"),
            c_floor_ns_m=ProvenanceField(17.5, "assumed", "provisional firm floor damping"),
            tire_solref=(-2050.0, -16.5),
            caster_solref=(-1650.0, -13.5),
            floor_solref=(-2250.0, -17.5),
            modal=ModalParameters(
                masses=(0.11, 0.08, 0.08, 0.22, 0.11),
                stiffness_diag=(2300.0, 1850.0, 2050.0, 2900.0, 1550.0),
                damping_diag=(15.0, 12.0, 13.0, 20.0, 18.0),
                heave_roll_coupling=260.0,
                heave_pitch_coupling=300.0,
                roll_pitch_coupling=85.0,
                heave_flat_coupling=-460.0,
                recovery_tau_s=0.032,
                provenance="assumed",
            ),
            notes="Provisional assumed firm 600 mm profile pending P0 bench captures.",
        ),
    }
