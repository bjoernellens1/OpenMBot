# 4-Layer Adaptive Hybrid Map (`firmware/core/hybrid_map.py`)

OpenMBot's on-device adaptive hybrid map ([firmware/core/hybrid_map.py](../firmware/core/hybrid_map.py)) models **coarse straight walls as compact vector lines** while selectively allocating **`2 cm` fine detail patches** and **exact vector primitives** only where geometry is complex and sensor/pose precision actually justify it.

> **Hardware safety boundary (`SECURITY.md`):** All benchmark results below are from 3D MuJoCo physics simulations and host unit tests. **No physical robot actuation has been performed.**

## 1. Architecture (Zero NumPy, ESP32 PSRAM-Ready)

| Layer | Representation | Payload Size | Purpose |
|---|---|---:|---|
| **Layer 1: Vector Walls** | `WallLine(x0, y0, x1, y1, nx, ny, obs, rmse)` | ~`28 B` / wall | Straight room walls extracted via TLS fit with free-space doorway consistency checks; flat mid-wall fine patches auto-prune back to Layer 1. |
| **Layer 2: Coarse Sparse Grid** | Hashed `16 × 16` tiles at `6 cm/cell` (`0.96 m × 0.96 m`) | `768 B` / tile | Free/unknown/frontier tracking across arbitrary floorplans without wasting memory on empty exterior space. |
| **Layer 3: Gated `2 cm` Detail Patches** | Packed `1 B/cell` (`12 × 12` = `0.24 m × 0.24 m`) | `144 B` / patch | Allocated **only** when all 3 gates pass (below); preserved around clutter, corners, and doorway jambs (`wall_end_keep_m = 0.16 m`). |
| **Layer 4: Exact Tactile & Cliff Vectors** | `TactileContact` & `HazardSegment` | ~`28 B` / item | Sub-cell virtual-bumper impacts (low 3 cm curbs invisible to sonar) and permanent overhang cliff ledges (never erased by sonar). |

### Three-Gate Split Criterion (Locked Winner: `H5_tight_wall_040`)
A sonar hit triggers or updates a `2 cm` detail patch **only if**:
1. **Precision gate (`range_m <= 0.65 m`):** refuses blurred wide-cone far echoes (`±13°` sonar cone widens with range).
2. **Pose-certainty gate (`pose_std_m <= 0.035 m`):** refuses writing fake `2 cm` detail when odometry is drifting/slipping.
3. **Complexity & multi-view gate:** hit is either **non-wall** (`wall_residual > 0.040 m`) or near a **wall corner / doorway jamb** (`<= 0.16 m` from a wall endpoint) and confirmed from `>= 2` viewing octants (or `>= 3` close residual hits). Flat mid-wall patches (`>= 80%` wall-explained) are automatically pruned back to Layer 1.

## 2. 3D MuJoCo Multi-Scale Benchmark Results

Run via:

```bash
python3 -m sim.mujoco.hybrid_map_bench --duration 75 --out /tmp/hybrid_map.json
```

Evaluated on identical 3D rigid-body stock mBot2 traces (calibrated drivetrain, `160 ms` shield lag, `±13°` 5-ray sonar, 40 Hz quad-color overhangs, thin `2.8–3.5 cm` chair legs, low `3.2 cm` tactile curbs, tight `0.48–0.52 m` doorways, and injected wheel-slip drift windows) across **3 training worlds** and **2 disjoint unseen held-out worlds**.

### Training Suite (3 Multi-Scale Worlds, 75 s each)

| Variant | Wall Err | Clutter Recall (Err) | Doorway Clear | False-Occ | Cliff Err | Fine Patches (Pruned) | Walls | Total RAM | Update µs/tick | Score |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| `B0_coarse_6cm` | 7.80 cm | 1.00 (0.86 cm) | 37.0% | 7.46% | 1.30 cm | 0.0 (0.0) | 0.0 | 9.28 KiB | 9.8 µs | 17.94 |
| `B1_fine_uniform_2cm` | 6.82 cm | 1.00 (0.21 cm) | 51.9% | 4.25% | 1.30 cm | 103.3 (0.0) | 0.0 | 23.81 KiB | 30.0 µs | 12.17 |
| `B2_naive_quadtree` | 6.82 cm | 1.00 (0.21 cm) | 51.9% | 4.48% | 1.30 cm | 42.3 (0.0) | 0.0 | 15.23 KiB | 20.4 µs | 25.39 |
| **`H5_tight_wall_040` (default)** | **7.55 cm** | **1.00 (0.42 cm)** | **51.9%** | **2.73%** | **1.30 cm** | **20.3 (1.0)** | **6.7** | **12.32 KiB** | **60.1 µs** | **30.97** |
| `H8_tight_040_1view` | 7.48 cm | 1.00 (0.42 cm) | 51.9% | 2.28% | 1.30 cm | 20.0 (1.7) | 5.7 | 12.25 KiB | 59.3 µs | 32.27 |

### Disjoint Held-Out Suite (2 Unseen Multi-Scale Worlds, 75 s each) & `dt = 0.001 s`

| Variant / Split | Wall Err | Clutter Recall (Err) | Doorway Clear | False-Occ | Cliff Err | Fine Patches | Walls | Total RAM | Score |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| `B0_coarse_6cm` | 5.31 cm | 1.00 (0.10 cm) | 55.6% | 4.07% | 0.85 cm | 0.0 | 0.0 | 11.66 KiB | 39.01 |
| `B1_fine_uniform_2cm` | 4.49 cm | 1.00 (0.00 cm) | 55.6% | 4.69% | 0.85 cm | 135.0 | 0.0 | 30.65 KiB | 10.08 |
| `B2_naive_quadtree` | 4.49 cm | 1.00 (0.00 cm) | 55.6% | 4.45% | 0.85 cm | 44.0 | 0.0 | 17.86 KiB | 31.09 |
| **`H5_tight_wall_040` (default)** | **4.46 cm** | **1.00 (0.00 cm)** | **72.2%** | **3.40%** | **0.85 cm** | **24.0** | **7.0** | **15.23 KiB** | **43.51** |
| **`H5` (`dt = 0.001 s` convergence)** | 9.59 cm | 1.00 | — | 3.28% | — | 17 | 5 | 11.58 KiB | — |

## 3. Integration into `EXPLORE` Mode
[SafeActiveExplorer](../firmware/core/explore.py) automatically runs `AdaptiveHybridMap` alongside its coarse room-first planner (`use_hybrid_map=True`), feeding floor poses, sonar, virtual-bumper tactile contacts, and overhang ledges into all 4 layers, applying `local_clearance_m()` cautious speed modulation near `2 cm`-resolved clutter, and reporting `wall_count`, `fine_patches`, `tactile_count`, `hazard_vecs`, and `hybrid_bytes` in `status_dict()`. Closed-loop MuJoCo verification across 4 overhang worlds confirmed **0/4 falls**, **0 hazard re-entries**, **`97.5%–98.5%` Room-1 coverage before doorway exit**, and **`<= 0.09°` max nose dip**.
