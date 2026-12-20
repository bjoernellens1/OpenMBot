# Anti-Slip / Traction-Control FP32 Policy (Tier 1 #7)

> Simulation-only 3D MuJoCo qualification; zero physical robot actuation. See [SECURITY.md](../SECURITY.md).

## Problem

Stock mBot2 open-loop drive commands break traction during aggressive launches on dusty/slick tiles (`mu = 0.14..0.24`), sudden mid-run transitions onto low-friction patches, asymmetric split-`mu` floors (`0.85` vs `0.15..0.22`) that induce yaw spin-out, and fast slick corners. Fixed acceleration caps prevent slip only by crawling on high-grip floors (`57.9%` high-grip speed), while naive rule-based slip cutoffs (`v_slip > 0.04 -> 50%` cut) chatter and induce braking lockup at cruise speed.

## Architecture, Causal Sensors & Non-Bypassable Safety

[firmware/core/traction_fp32.h](../firmware/core/traction_fp32.h) (`TC4_tiny_6h`: `10 -> 6 -> 2`, **80 FP32 parameters = 320 B `.rodata`**, **0 B static internal DRAM**, zero heap) fuses **100% stock sensors** with zero privileged ground truth:

- **10 causal inputs**: requested forward speed `v_req_norm`, requested linear accel `a_req_norm`, encoder-vs-IMU accel discrepancy `a_mismatch = a_wheel_enc - a_imu_x`, causal complementary-filtered slip `v_slip_est = v_wheel_enc - v_imu_fused`, rotational slip `yaw_slip = w_enc_z - gyro_z`, differential wheel spin `wheel_asym = |v_l - v_r| - |w_req * track|`, lateral cornering load `|a_imu_y|`, 200 Hz IMU high-frequency vibration RMS `imu_hf_vib`, onboard CyberPi mic high-frequency stick-slip spectral ratio `mic_hf_ratio = E_2_6kHz / E_total`, and previous throttle scale `prev_scale_v`.
- **Anti-cheat ambient noise robustness**: training and held-out evaluation inject loud broadband room claps and narrowband high-frequency ambient chirps so the policy cannot cheat on mic loudness alone; pure loud ambient mic noise with zero mechanical slip keeps `scale_v = 0.953` (no false cut).
- **Non-bypassable output bounds**: `scale_v = 0.18 + 0.82 * sigmoid(dv) in [0.18, 1.0]`, `scale_w = 0.25 + 0.75 * sigmoid(dw) in [0.25, 1.0]`, applied as `v_out = v_req * scale_v`, `w_out = w_req * scale_w` — can never amplify beyond `(v_req, w_req)` or bypass deterministic speed/braking shields.
- **Python parity**: [firmware/core/traction_fp32.py](../firmware/core/traction_fp32.py) (`TractionControlFP32`, MicroPython + CPython compatible, zero NumPy) matches `traction_fp32.h` to `< 1e-5` and integrates cleanly as an optional hook on `WaypointController(..., traction_fp32=TractionControlFP32)` in [openmbot/nav/control.py](../openmbot/nav/control.py).

## 3D MuJoCo Disjoint Held-Out Results & Sensor Ablation

Evaluated by [sim/mujoco/traction_control_train.py](../sim/mujoco/traction_control_train.py) across **15 disjoint unseen held-out episodes** spanning 5 grip regimes (`high_grip_sprint`, `slick_tile_launch`, `sudden_slick_patch`, `split_mu_drag`, `slick_corner_turn`):

| Method | Params / `.rodata` | Composite Score | Grip-Loss % | Peak Slip | Yaw Err (`split/corner`) | High-Grip Speed % |
|---|---:|---:|---:|---:|---:|---:|
| `TC0_raw` (open-loop) | 0 / 0 B | 19.64 | 17.02% | 0.288 m/s | 15.7° | 100.0% |
| `TC1_fixed_slew` (`0.35 m/s²`) | 0 / 0 B | 10.91 | 5.65% | 0.197 m/s | 20.4° | 57.9% (crawls) |
| `TC2_classical_slip` (`v_slip>0.04`) | 0 / 0 B | 2.81 | 32.63% | 0.285 m/s | 12.8° | 100.0% |
| `TC3_fp32_imu_enc` (no HF/mic) | 106 / 424 B | 26.21 | 11.51% | 0.246 m/s | 14.5° | 94.6% |
| **`TC4_fp32_imu_enc_mic` (`TC4_tiny_6h`, shipped)** | **80 / 320 B** | **29.75 (+10.11)** | **8.93% (-47.5%)** | **0.238 m/s** | **12.4° (-21.0%)** | **95.1%** |
| `TC4_small_8h` (ablation) | 106 / 424 B | 29.47 | 9.89% | 0.242 m/s | 13.8° | 96.8% |
| `TC4_teacher_12h` (teacher) | 158 / 632 B | 25.45 | 11.79% | 0.258 m/s | 15.5° | 96.7% |

Key per-regime gains of `TC4_tiny_6h` over `TC0_raw` and `TC3_fp32_imu_enc` (held-out):
- **`slick_tile_launch`**: grip loss `18.8% -> 10.4% (TC3) -> 7.4% (TC4)` (`-60.6%` vs `TC0`).
- **`sudden_slick_patch`**: grip loss `20.7% -> 17.4% (TC3) -> 11.3% (TC4)` (`-45.4%` vs `TC0`), yaw error `5.5° -> 3.9°`.
- **`split_mu_drag`**: yaw spin-out error `11.6° -> 9.2° (TC3) -> 4.9° (TC4)` (`-57.8%` vs `TC0`, `-46.7%` vs `TC3`), grip loss `20.4% -> 13.5%`.
- **`slick_corner_turn`**: grip loss `25.3% -> 12.5%` (`-50.6%` vs `TC0`).
- **`high_grip_sprint`**: `0.0%` grip loss, `95.1%` speed retained (`>= 90%` requirement).

### Timestep Convergence (`dt = 0.001 s`, 5 Unseen Episodes)

| Method | Composite Score | Grip-Loss % | Peak Slip | Yaw Err | High-Grip Speed % |
|---|---:|---:|---:|---:|---:|
| `TC0_raw` | 25.02 | 14.19% | 0.283 m/s | 14.2° | 100.0% |
| `TC2_classical_slip` | 10.68 | 26.78% | 0.287 m/s | 14.1° | 100.0% |
| `TC3_fp32_imu_enc` (no HF/mic) | 28.12 | 11.07% | 0.248 m/s | 14.1° | 95.6% |
| **`TC4_tiny_6h` (shipped)** | **30.51 (+5.49)** | **9.65% (-32.0%)** | **0.244 m/s** | **14.1°** | **95.7%** |

## Reproducing

```bash
PYTHONPATH=. python3 sim/mujoco/traction_control_train.py --workers 16 --gens 16 --pop 20 --export-h firmware/core/traction_fp32.h
PYTHONPATH=. pytest -q tests/test_traction_fp32.py tests/test_ram_budget.py tests/test_sim_nav.py
```
