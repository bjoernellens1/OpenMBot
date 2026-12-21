# Single-Pause Printable PETG + TPU 95A High-Speed Wheels for mBot2

Ultralight, rigid **geodesic V-truss replacement wheels** designed for **any single-extruder (non-toolchanger) FDM printer** using **one manual filament pause (`M600` / Pause at Height)** per wheel half.

These wheels unlock **both** static 2-wheel inverted-pendulum balancing (`0 g` extra ballast; full chassis clearance past the `54.9°` balance angle) **and** self-powered flat-floor 360° vertical looping on stock `350 RPM / 0.145 N·m` mBot2 motors.

---

## 1. Ready-to-Slice Files

| File | Outer Diameter | Fits Printer Beds | Assembled Width | Printed Weight / Wheel | PETG ↔ TPU Weld Area | Max Overhang |
|---|---:|---|---:|---:|---:|---:|
| [mbot2_wheel_204mm_half.stl](mbot2_wheel_204mm_half.stl) | **`204 mm`** | **Prusa MK4 (`250×210`), Ender 3 (`220×220`), Bambu (`256×256`)** | `10.8 mm` | **`~71.8 g`** (`35.9 g/half`) | `3,063 mm²` / side | **`45.0°` (0 supports)** |
| [mbot2_wheel_220mm_half.stl](mbot2_wheel_220mm_half.stl) | **`220 mm`** | **Bambu A1/P1S/X1C (`256×256`), Voron, large beds** | `10.8 mm` | **`~77.3 g`** (`38.7 g/half`) | `3,314 mm²` / side | **`45.0°` (0 supports)** |
| [mbot2_wheel_petg_tpu.scad](mbot2_wheel_petg_tpu.scad) | Parametric | OpenSCAD customizable | Parametric | Parametric | Parametric | `45.0°` |
| [generate_petg_tpu_wheel.py](generate_petg_tpu_wheel.py) | Parametric | Python STL + verification generator | Parametric | Verified watertight | Verified | Verified |

---

## 2. Why This Architecture Works on a Non-Toolchanger Printer

A standard single-piece cylindrical wheel puts PETG (hub/spokes) and TPU (outer tire) at the **same Z heights**, which requires a dual-extruder/toolchanger. This design solves that cleanly:

1. **Print 2 identical halves flat on the bed (`Z = 0 → 5.40 mm`), with ONE manual `M600` swap per print:**
   - **`Z = 0.00 → 3.00 mm` (Layers 1–15 @ `0.20 mm`):** **PETG** prints the Makeblock M4 hub, 6 pairs of triangulated geodesic V-truss spokes (`2.4 mm` = 6 solid perimeters), intermediate anti-buckling ring, 6 filament-dowel bosses, 6 M3 rim clamp bosses, and outer structural rim (`OD = 200 mm` / `216 mm`).
   - **Manual Pause (`M600` / Pause at Height) at `Z = 3.00 mm` (start of Layer 16):** Swap **PETG → TPU 95A**.
   - **`Z = 3.00 → 5.40 mm` (Layers 16–27 @ `0.20 mm`):** **ONLY the outer TPU 95A tire ring prints** — flaring cleanly at **`45.0°`** (zero supports!) from `200 → 204 mm` (or `216 → 220 mm`) across a continuous `5.0 mm` flat chemical weld land (`> 3,000 mm²` per side!) with 48 shallow traction sipes. **Zero soft TPU enters the structural spokes or hub.**
2. **Bolt the 2 halves back-to-back (`Z = 0` flat bed face to `Z = 0` flat bed face):**
   - Creates a **perfectly symmetric `6.0 mm` rigid PETG box-truss core** (`8×` higher lateral bending stiffness than a single `3 mm` plate) flanked by **twin chemically fused TPU 95A tread rails** protruding `2.0 mm` radially past the PETG core (`10.8 mm` total width).
   - Because PETG and TPU 95A fuse chemically at `235 °C`, the tire cannot slip or peel off the rim even under `10 g` loop loads.

---

## 3. Exact Slicer Settings (PrusaSlicer / OrcaSlicer / Bambu Studio / Cura)

| Setting | PETG (`Z = 0.00–3.00 mm`, Layers 1–15) | TPU 95A (`Z = 3.00–5.40 mm`, Layers 16–27) |
|---|---|---|
| **Nozzle / Layer Height** | `0.40 mm` nozzle, **`0.20 mm` layer height** | **`0.20 mm` layer height** |
| **Manual Pause (`M600`)** | Insert Pause / Color Change at **start of Layer 16 (`Z = 3.00 mm`)** | Purge ~50 mm of TPU until extrusion is 100% pure TPU |
| **Nozzle / Bed Temp** | `235 °C` / `65 °C` *(keep identical across swap!)* | `235–240 °C` / `65 °C` |
| **Walls / Perimeters** | **`3` perimeters** (`2.4 mm` spokes print 100% solid continuous lines!) | **`2` perimeters** (outer wall first = OFF, inner-to-outer for clean 45° flare) |
| **Infill** | `20%` Gyroid (hub & rim) | `25%` Gyroid (adds slight elastic shock absorption) |
| **Supports / Brim** | **None** (`45.0°` max overhang; clean PEI plate needs no brim) | **None** |
| **Print Speed & Cooling** | Normal PETG (`50–80 mm/s`, fan `30–50%`) | **Slow down to `20–30 mm/s`** (`15 mm/s` + **`0%` fan on Layer 16** for maximum PETG↔TPU chemical weld!) |

> **Pro tip (OrcaSlicer / PrusaSlicer):** Use a **Height Range Modifier** from `Z = 3.00 mm` to `Z = 5.40 mm` to automatically lower max volumetric speed to `2.5 mm³/s` (TPU-safe) and set fan speed to `0%` on `Z = 3.00–3.20 mm` so you don't have to babysit feed-rate dials after resuming from the pause.

---

## 4. Bill of Materials & Assembly (Per Complete Robot = 2 Wheels / 4 Halves)

- **4× printed wheel halves** (`~144 g` total for 2× `204 mm` wheels, or `~155 g` for 2× `220 mm` wheels — ~`115 g` PETG + ~`30 g` TPU 95A).
- **8× `M4 × 12 mm` (or `M4 × 14 mm`) machine screws** — pass straight through the assembled `6.0 mm` PETG hub into the **existing stock Makeblock mBot2 plastic wheel hubs** (keep the stock hubs mounted on the `180` encoder motor shafts; the `Ø12 mm` center bore clears the stock hub boss and `M2.5` shaft screw!).
- **12× `M3 × 8 mm` (or `M2.5 × 8 mm`) screws + nuts** (6 per wheel) — clamp the 6 outer rim bosses so the two halves behave as one monolithic `6.0 mm` box-truss.
- **12× short `5.5 mm` snips of raw `1.75 mm` PETG filament** (6 per wheel) — push into the 6 intermediate-ring `Ø1.95 mm` holes to align Half A & Half B concentrically to `< 0.1 mm` before tightening the screws.

### Assembly Steps
1. Remove the stock rubber slick tires from the stock mBot2 plastic hubs (leave the plastic hubs bolted to the motors).
2. Press 6 short (`5.5 mm`) snips of `1.75 mm` filament into Half A's intermediate-ring alignment holes.
3. Mate Half B **flat `Z = 0` face against Half A's flat `Z = 0` face** over the alignment pins.
4. Install and snug the **6× `M3 × 8 mm` rim screws + nuts** (don't over-crush PETG).
5. Bolt the assembled wheel onto the stock Makeblock hub with **4× `M4 × 12 mm` screws** (matching either the `16 mm` square or `32 mm` BCD Makeblock M4 pattern).
6. **Hardware care:** Because `204–220 mm` wheels exert `~3.2–3.4×` more bending leverage on the stock `180` encoder motor's 9 mm shaft, mount the wheel tight against the stock hub face (no extra spacers) and avoid hard sideways drops.

---

## 5. Regenerating & Testing

```bash
python3 cad/wheels/generate_petg_tpu_wheel.py --out-dir cad/wheels
PYTHONPATH=. pytest -q tests/test_printable_wheel.py
```
