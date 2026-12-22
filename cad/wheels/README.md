# Printable PETG + TPU 95A High-Speed Wheels & Accessories for mBot2

Audit-hardened, support-free **geodesic V-truss replacement wheels** and companion front-end hardware designed for **any single-extruder (non-toolchanger) FDM printer**. The wheels use **one manual filament pause (`M600` / Pause at Height)** per wheel half to combine a rigid PETG structural core with chemically bonded TPU 95A tires.

All mounting datums, fastener stacks, and clearances are cross-checked against the third-party `MBOT2.STEP` assembly (see [docs/ROBOT-MODEL.md](../../docs/ROBOT-MODEL.md)) and an independent Codex `gpt-6.3-astra` CAD/DFM audit. Because `MBOT2.STEP` is a third-party reference rather than metrology on your specific robot, verify hole alignment and clearances on the physical chassis before tightening.

---

## 1. Ready-to-Slice Files

### A. Single-Pause PETG + TPU 95A Wheels (Print 2 Identical Halves per Wheel)

| File | Outer Diameter | Fits Printer Beds | Assembled Width (Crown) | Printed Mass / Wheel (Solid) | PETG ↔ TPU Weld Area | Max Overhang |
|---|---:|---|---:|---:|---:|---:|
| [mbot2_wheel_204mm_half.stl](mbot2_wheel_204mm_half.stl) | **`204 mm`** | **Prusa MK4 (`250×210`), Ender 3 (`220×220`), Bambu (`256×256`)** | `12.0 mm` (`2.0 mm`) | **`~77.2 g`** (`88.3 g`) | `3,063 mm²` / side | **`45.0°` (0 supports)** |
| [mbot2_wheel_220mm_half.stl](mbot2_wheel_220mm_half.stl) | **`220 mm`** | **Bambu A1/P1S/X1C (`256×256`), Voron, large beds** | `12.0 mm` (`2.0 mm`) | **`~83.1 g`** (`95.1 g`) | `3,314 mm²` / side | **`45.0°` (0 supports)** |
| [mbot2_wheel_petg_tpu.scad](mbot2_wheel_petg_tpu.scad) | Parametric | OpenSCAD customizable (synchronized with Python generator) | Parametric | Parametric | Parametric | `45.0°` |
| [generate_petg_tpu_wheel.py](generate_petg_tpu_wheel.py) | Parametric | Python STL + `wheel_specs.json` generator | Verified | Verified | Verified | Verified |

### B. Companion Accessories (Caster Drop-Spacers, Leveling Shim & TPU Nose-Skid)

With `204 mm` or `220 mm` wheels, the stock caster sits `69.75 mm` / `77.75 mm` too high for level 3-wheel driving, and the unpowered chassis tips nose-down without a caster. Choose the accessory matching your operating mode:

| File | Material | Supports / Overhang | Printed Mass (Solid) | Purpose & Audited Mounting Interface |
|---|---|---|---:|---|
| [mbot2_caster_spacer_204mm.stl](mbot2_caster_spacer_204mm.stl) | PETG (`0.20 mm`) | **None (`45.0°` max)** | `~24.9 g` (`28.3 g`) | **Mode 1 (`204 mm`, 3-wheel driving):** Side-printed (`X_robot = print Z`) `+69.75 mm` ribbed PETG spacer anchored on STEP shared datum `(X = 72.142, Y = ±8.0 mm)`. Parallel `+X`-opening top quick-detach M4 U-slots; closed `45°` gable-roofed bottom M4 holes (`3.0 mm` front gable ligament) preserving the intact stock caster + quad stack (`+6.1 mm` clear of quad connector); main walls `≥ 3.4 mm` and `7.0 mm` open wrench clearance behind bolts. |
| [mbot2_caster_spacer_220mm.stl](mbot2_caster_spacer_220mm.stl) | PETG (`0.20 mm`) | **None (`45.0°` max)** | `~26.8 g` (`30.4 g`) | **Mode 1 (`220 mm`, 3-wheel driving):** Identical side-printed quick-detach spacer at `+77.75 mm` drop height. |
| [mbot2_caster_shim_2mm.stl](mbot2_caster_shim_2mm.stl) | PETG (`0.20 mm`) | **None (`0.0°` max)** | `0.76 g` | Optional `2.0 mm` PETG roller-leveling shim matching the shared `(72.142, ±8.0 mm)` flange (compensates the STEP `1.93 mm` roller height offset; note that adding the shim lowers the quad sensor by `2.0 mm`, so verify roller leveling and Quad RGB optical height separately). |
| [mbot2_tpu_nose_skid.stl](mbot2_tpu_nose_skid.stl) | **100% TPU 95A** | **None (`45.0°` max)** | `~14.8 g` (`19.0 g`) | **Mode 2 (caster-less 2-wheel balancing & looping):** Positively retained bumper centered on STEP ear hole `(X = 96.0, Z_axle = 0.0)` with **closed `45°` teardrop M4 holes**, `Ø7.7 mm` eccentric locating bosses inside `Ø8.0 mm` aluminum ears, dual `Ø3.7 mm` anti-rotation key bosses inside STEP `Ø4.2 mm` hex-ring holes `(89.07, ±4.0 mm)`, and zero rigid boss interference across the entire `0.0–0.5 mm` clamping stroke. Rigid-body tip-over contacts TPU first (`55.3°` on `204 mm`, `64.0°` on `220 mm`) with `> 18 mm` AABB (`> 23 mm` STEP) sonar clearance and `≥ 11.0 mm` STEP aluminum ear clearance (`11.05 mm` / `11.73 mm`). |
| [mbot2_caster_and_skid.scad](mbot2_caster_and_skid.scad) | Parametric | OpenSCAD (synchronized with Python generator) | — | Parametric OpenSCAD source for spacers, shim, and nose-skid. |
| [generate_accessories.py](generate_accessories.py) | Generator | Python STL + `accessories_specs.json` generator | Verified | Generates watertight STLs + mesh-derived clearance/contact specs. |

---

## 2. Single-Extruder Wheel Architecture (`M600` Pause)

1. **Print 2 identical halves flat on the bed (`Z = 0.00 → 6.00 mm`), with ONE manual `M600` swap per print:**
   - **`Z = 0.00 → 3.00 mm` (Layers 1–15 @ `0.20 mm`):** **PETG** prints the `Ø10.5 mm` center shaft-screw clearance bore, `Ø4.4 mm` M4 through-hole grid (`15.84 mm` square + `31.68 mm` cross BCD), 6 triangulated geodesic V-truss spoke pairs (`2.4 mm` solid perimeter struts), intermediate anti-buckling ring, reflection-symmetric kinematic 2-pin locating holes (`2× Ø1.85 mm` on the `90° / 270°` mirror axis + `4× Ø2.15 mm` relieved), 6 inward-shifted M3 rim clamp bosses (`5.8 mm` bolt-axis-to-TPU clearance), and outer structural rim.
   - **Manual Pause (`M600` / Pause at Height) at `Z = 3.00 mm` (start of Layer 16):** Swap **PETG → TPU 95A**.
   - **`Z = 3.00 → 6.00 mm` (Layers 16–30 @ `0.20 mm`):** **ONLY the outer TPU 95A tire ring prints** — flaring cleanly at **`45.0°`** (zero supports) across a `5.0 mm` flat weld land (`> 3,000 mm²` per side) into a smooth `1.0 mm` flat outer tread crown (`2.0 mm` combined full-radius contact width across both halves; zero soft TPU enters the spokes or hub).
2. **Bolt the 2 halves back-to-back (`Z = 0` flat bed face to `Z = 0` flat bed face):**
   - Produces a symmetric `6.0 mm` rigid PETG truss core flanked by twin TPU 95A tread rails (`12.0 mm` total width).

---

## 3. Recommended Slicer Settings

### Wheels (`mbot2_wheel_*_half.stl`)

| Setting | PETG (`Z = 0.00–3.00 mm`, Layers 1–15) | TPU 95A (`Z = 3.00–6.00 mm`, Layers 16–30) |
|---|---|---|
| **Nozzle / Layer Height** | `0.40 mm` nozzle, **`0.20 mm` layer height** | **`0.20 mm` layer height** |
| **Manual Pause (`M600`)** | Insert Pause / Color Change at **start of Layer 16 (`Z = 3.00 mm`)** | Purge ~50 mm of TPU until extrusion is 100% pure TPU |
| **Nozzle / Bed Temp** | `235 °C` / `65 °C` *(keep bed temperature identical across swap)* | `235–240 °C` / `65 °C` |
| **Walls / Perimeters** | **`3` perimeters** (`2.4 mm` spokes print solid continuous lines) | **`2` perimeters** (inner-to-outer wall order for clean `45°` flare) |
| **Infill** | `20%` Gyroid | `25%` Gyroid |
| **Supports / Brim** | **None** (`45.0°` max overhang) | **None** |
| **Speed & Cooling** | `50–80 mm/s`, fan `30–50%` | **`20–30 mm/s`** (`15 mm/s` + **`0%` fan on Layer 16** for stronger PETG↔TPU weld) |

### Caster Drop-Spacers (`mbot2_caster_spacer_*.stl`) & Nose-Skid (`mbot2_tpu_nose_skid.stl`)
- **Spacers (PETG):** Print **as-oriented in the STL** (lying flat on the solid `3.4 mm` rear back-plate so continuous PETG strands run the full `69.75–77.75 mm` bending span, with `0°` top U-slots and `45°` closed bottom gable holes — **zero supports**). Use `0.20 mm` layers, **`4` perimeters**, `25%` Gyroid infill.
- **Nose-Skid (100% TPU 95A):** Print flat on `Z = 0` (`0.20 mm` layers, `3` perimeters, `20–25%` Gyroid infill, **zero supports**; teardrop M4 holes and eccentric ear bosses stay `≤ 45.0°`).

---

## 4. Bill of Materials & Assembly

### Complete Wheel Set (2 Wheels = 4 Printed Halves)
- **Preparation (required):** Remove the stock rubber tires from both stock mBot2 plastic wheel rims before mounting (retaining the stock rubber tires interferes with the printed V-truss spokes). Keep the bare stock plastic rims bolted to the encoder motor shafts.
- **Filament:** ~`108 g` PETG + ~`47 g` TPU 95A (`204 mm` set) or ~`116 g` PETG + ~`50 g` TPU 95A (`220 mm` set).
- **8× `M4 × 20 mm` machine screws + 8× `M4` hex nuts + 16× `M4` washers** — the stock mBot2 plastic wheel rim has unthreaded `Ø4.2 mm` clearance holes (`8.0 mm` thick; the central `Ø10.2 mm` STEP feature is a `0.8 mm` recess rather than a locating boss, so the wheel centers on its 4× M4 through-bolts). Through-bolting `6.0 mm` PETG core + `8.0 mm` stock rim (`14.0 mm` grip) requires `M4 × 20 mm` hardware with nuts and washers on the inboard rim face; verify radial runout on the bench as you snug the 4 bolts evenly.
- **12× `M3 × 10 mm` machine screws + 12× `M3` nuts (+ optional washers)** — clamp the 6 outer rim bosses per wheel (`6.0 mm` PETG core + nut; `5.8 mm` bolt-axis-to-TPU clearance).
- **4× short `5.5 mm` snips of raw `1.75 mm` filament** (2 per wheel) — press into the **two tight locating holes (`Ø1.85 mm`) on the `90° / 270°` reflection axis**, then flip Half B face-to-face (`Z = 0` to `Z = 0`) across that axis so both tight pins, all 8 M4 holes, and all 6 M3 holes align cleanly (the other 4 pin holes are relieved to `Ø2.15 mm` to avoid print-shrinkage over-constraint).

### Mode 1: Caster Drop-Spacer + Intact Stock Caster & Quad Stack
- **Top (chassis front flange, `2.0 mm` aluminum + `4.6 mm` PETG = `6.6 mm` grip):** `2× M4 × 12 mm` (or `14 mm`) screws + `2× M4` nuts + washers. To detach, loosen both screws ~1 turn and slide the spacer straight rearward (`-X`) off both parallel `+X` U-slots.
- **Bottom (intact stock caster bracket `2.0 mm` + quad sensor `7.0 mm` + `4.6 mm` PETG):** The lower quad housing recess provides `3.5 mm` radial head clearance (`Ø7.0 mm` max head — **do NOT place a `Ø9 mm` washer inside the quad recess!**):
  - **Unshimmed (`13.6 mm` grip):** `2× M4 × 20 mm` **ISO 4762 socket-head cap screws (`Ø7.0 mm` head, no lower washer)** + `2× M4` upper washers + `2× M4` DIN 934 hex nuts inside the open spacer window (`6.4 mm` protrusion for `0.8 mm` washer + `3.2 mm` nut).
  - **With `2.0 mm` leveling shim (`15.6 mm` grip):** `2× M4 × 25 mm` **ISO 4762 socket-head cap screws (`Ø7.0 mm` head, no lower washer)** + `2× M4` upper washers + `2× M4` hex nuts (`9.4 mm` protrusion).

### Mode 2: Positively Retained TPU Nose-Skid
- **2× `M4 × 16 mm` machine screws + 2× `M4` DIN 985 nylon-lock nuts (`5.0 mm` height) + 2× `Ø12 mm × 1.0 mm` M4 fender washers** (`5.0 mm` TPU arm + `2.0 mm` aluminum plate + `1.0 mm` fender washer + `5.0 mm` locknut = `13.0 mm`, leaving full nylon-ring engagement). Place the `Ø12 mm` fender washers on the outboard aluminum ear faces to bridge the `Ø8.0 mm` ear holes positively; squeeze the flexible TPU arms gently inward by ~`1.5 mm` per side to snap the `Ø7.7 mm` ear bosses and dual `Ø3.7 mm` anti-rotation bosses into the aluminum ear holes before tightening.

---

## 5. Engineering Caveats & Bench Qualification Notes

- **PETG ↔ TPU adhesion test first:** Chemical adhesion across a manual `M600` pause varies substantially with filament brands, moisture, nozzle temperature, and fan state. Print a small two-material peel coupon and flex-test the bond before high-acceleration trials.
- **Track width & shaft bending leverage:** Bolting the `6.0 mm` core onto the outboard face of the retained stock plastic rims (`|Y| = 61 mm`) shifts the wheel center planes to `|Y| = 64 mm` (**`128 mm` effective track**, `inboard TPU at |Y| = 58 mm` = `+12.0 mm` clear of aluminum side plates) and increases motor-shaft overhang and lateral leverage (`3.2–3.4×` wheel radius). Avoid hard lateral drops and verify shaft runout on the bench.
- **Rotational inertia & control retuning:** Printed `204–220 mm` wheels have `~30–38×` higher spin inertia (`0.00054–0.00068 kg·m²` per wheel, before retained stock rim mass) than stock `64.5 mm` wheels. Existing stock-wheel controllers must be retuned; static 2-wheel equilibrium shifts to roughly `52°–56°` nose-up depending on accessories, and self-powered 360° looping (`220 mm` strongest candidate on `R = 0.34–0.38 m` track) remains a simulation target sensitive to rolling resistance and actual drivetrain losses until bench-verified.
- **Caster leveling & quad calibration:** In `MBOT2.STEP`, the stock roller sits `1.93 mm` above nominal tire ground while the modeled quad sensor sits ~`11.9 mm` above nominal ground. Adding [mbot2_caster_shim_2mm.stl](mbot2_caster_shim_2mm.stl) compensates the `1.93 mm` roller height offset within `0.07 mm`, but also lowers the quad sensor by `2.0 mm` (to ~`9.9 mm`, below Makeblock's `12–13 mm` recommendation). Measure actual assembled pitch and Quad RGB optical height separately on the physical robot before deciding whether to install or scale the shim.

---

## 6. Regenerating & Testing

```bash
python3 cad/wheels/generate_petg_tpu_wheel.py --out-dir cad/wheels
PYTHONPATH=. python3 cad/wheels/generate_accessories.py --out-dir cad/wheels
PYTHONPATH=. pytest -q tests/test_printable_wheel.py
```

### Ø25 mm POM Ball Roller Caster for Stock `64.5 mm` Wheels (Gym-Ball & Flat-Floor)

[Section preview](ball_caster_preview.png) · [Measured clearances](ball_caster_specs.json) · [OpenSCAD](mbot2_ball_caster.scad) · [Physics model](../../docs/BALL-CASTER-PHYSICS.md)

Omnidirectional 2-piece bolted PETG clamshell replacing the stock fixed-axis mBot2 roller to eliminate lateral yaw scrub on curved gym balls and flat floors.

- **Print files:** [mbot2_ball_caster_left.stl](mbot2_ball_caster_left.stl) and [mbot2_ball_caster_right.stl](mbot2_ball_caster_right.stl) (`~15.1 g` PETG total solid / `~14 g` FDM + `~11.6 g` POM ball, **`44.36°`** max overhang, **zero supports**). Print both halves in dry PETG with the flat split seam on the build plate (`0.4 mm` nozzle, `0.16–0.20 mm` layers, `5` perimeters, `40%` Gyroid infill; keep Z-seams off the 4 upper bearing facets; deburr elephant foot lightly without enlarging the capture lips).
- **Ball & retention:** Drop one polished **`Ø25.00 mm` POM/Acetal ball** (`~11.6 g`) between the halves and close flush with **`2× M3 × 30 mm` socket-head screws + `2× M3` nylon-lock nuts** (`≤ 4 mm` tall, `≤ 6.4 mm` across corners). Four upper oblique bearing facets provide `+0.15 mm` radial (`0.30 mm` diametral) running clearance with `+0.45 mm` relief elsewhere; the `23.03 mm` bottom mouth and `19.04 mm` side debris outlets retain the `Ø25.00 mm` sphere positively without flexing the print.
- **Chassis & Quad RGB mounting (STEP shared datum `X = 72.142, Y = ±8.0 mm`):** Remove the stock caster bracket and roller (STEP solids 26–27). Seat the `2.0 mm` stepped mounting tongue (`2.80 mm` wall above the `45°` M4 gable apex) between the unchanged Quad RGB sensor and aluminum chassis flange. Fasten from below with **`2× ISO 4762 M4 × 18 mm` plain (non-knurled `Ø7.0 mm` max head) socket-head screws** (**no lower washers** — the quad recess has `3.5 mm` radial clearance!), plus **`2× Ø9 × 0.8 mm` upper washers + `2× M4` DIN 985 nylon-lock nuts** above the chassis (`11.0 mm` grip + `0.8 mm` washer + `5.0 mm` locknut = `16.8 mm`).
- **Clearances & gym-ball caveats:** Ball center is `(43.5, 0, −19.75) mm` (`Z_bottom = −32.25 mm`, `5.0 mm` flat-floor lip clearance, underside beveled up to `10.0 mm` at rear/front ears). Accounting for the `|Y| = 57 mm` lateral wheel bulge on a rigid `Ø600–650 mm` gym ball, minimum housing clearance is **`2.76–2.92 mm`** (`+2.98° / +2.74°` equilibrium pitch); heavy PVC indentation under bounce can still narrow this gap, so verify real-world lip clearance on your inflated ball. Because the POM ball slides against PETG facets (sliding drag `~0.2–0.3 ×` caster load depending on surface finish), test smooth-floor rolling vs sliding and optionally apply a tiny smear of dry PTFE/silicone lubricant on the 4 upper bearing facets. **Do not combine** with the `204 / 220 mm` drop-spacers (their rear spine intersects the `Ø25 mm` ball envelope).
- **Regenerating:** Run `FREECAD_PYTHON=<freecad-python> python3 cad/wheels/generate_ball_caster.py` (uses `--step` for local `MBOT2.STEP` verification and writes `ball_caster_preview.png` beside the STLs by default). Run `PYTHONPATH=. pytest -q tests/test_printable_wheel.py tests/test_ball_caster.py`.
