# C5 odometry replay

The benchmark uses the current Mapper with the gyro weight set to zero for F0 and its existing encoder/gyro blend for F1. Both replay the same encoder timestamps and use the same calibration. Calibration estimates static gyro bias and individual wheel scales from the designated stationary and straight tuning run. Held-out simulator poses are reserved for scoring. The room model supplies truth before noise, asymmetric wheel slip, and missing sensor intervals are applied to the observations. No map alignment or sonar correction enters the replay.

```sh
python -m scripts.odometry_baselines --save-traces odometry-traces.json
python -m scripts.odometry_baselines --use-traces odometry-traces.json
```

The same recording reproduced calibration, availability and all error metrics exactly. Timing is excluded from that equality check.

| Held-out motion | Wheel-only position RMSE | Encoder/gyro position RMSE | Wheel-only heading RMSE | Encoder/gyro heading RMSE |
| --- | ---: | ---: | ---: | ---: |
| Straight and stop | 3.12 mm | 3.43 mm | 0.0028 rad | 0.0089 rad |
| Turns and reverse | 2.43 mm | 2.48 mm | 0.0108 rad | 0.0093 rad |
| Loop with asymmetric slip | 209.98 mm | 112.52 mm | 0.3135 rad | 0.1551 rad |
| Dropout and resume | 32.98 mm | 33.04 mm | 0.1208 rad | 0.1213 rad |

Both baselines hold the last pose through missing encoder observations. The dropout case publishes fresh encoder updates at 89.5% of expected wheel polls. Scores include the held samples. Each recording also reports one-second relative errors, endpoint position and heading error, return-to-origin distance, and mean update time. These traces qualify the software replay contract. Physical trajectories and independently synchronized ground truth remain a separate gate.

## Frozen F2 comparison

Use the saved tuning and held-out traces for the planar EKF comparison. Tune on designated inputs only. Compare the candidate at the original timestamps and in the original starting frame.

- For the two nominal trajectories, absolute and one-second relative position RMSE may exceed the better baseline by at most 10 mm. The corresponding heading limit is 0.03 rad.
- For the slip loop, improve absolute position or heading RMSE by at least 20% over the existing encoder/gyro baseline. The other metric may grow by at most 20 mm or 0.03 rad respectively.
- For the dropout case, absolute position and heading RMSE may grow by at most 15 mm and 0.05 rad over the existing encoder/gyro baseline. Report prediction and sensor availability explicitly through the dropout.
- Check every state and covariance for finite values, require a symmetric positive semidefinite covariance and report accepted and rejected innovations. Record p50, p95, p99 and maximum host update times. Physical accuracy, compute budgets and deadline evidence govern promotion on the board.

Freeze float64 reference output after the accuracy comparison. For a later numerical candidate on the same fixtures, allow a maximum per-sample deviation of 1 mm in position, 0.001 rad in heading and 0.001 m/s in velocity. Covariance diagonals may differ by up to 1% plus an absolute floor of 1e-8 in the component's squared units. Require the same update acceptance and freshness decisions before evaluating any speedup.

## F2 float64 reference evidence

The offline benchmark uses NumPy for covariance prediction, Joseph-form correction and innovation checks. It builds joint wheel-speed and yaw noise from both encoder variances, includes their cross-covariance, and falls back to speed-only correction when the joint observation is rejected. A wheel sample after a substantial gap starts a new interval. When gyro data drops out, prediction can use recent wheel yaw from an accepted joint correction or an accepted wheel-only interval that lacked continuous gyro coverage. A speed-only correction after joint rejection retains the forward speed correction and discards the candidate wheel yaw. The published estimate carries position, heading, velocity, gyro bias, covariance, measurement ages, update outcome and quality. This leaves the production Mapper in place pending qualification.

Run with NumPy installed in the benchmark environment:

```sh
python -m scripts.planar_ekf --traces odometry-traces.json --save-reference odometry-f64.json
```

With NumPy 2.4.6, all four held-out simulation gates passed. Covariances stayed finite, symmetric and positive definite in these runs. The reference file reproduced byte for byte on a second replay and records the input trace digest. It contains every estimate and the wheel correction decision needed for a later numerical comparison.

| Held-out motion | F2 position RMSE | F2 heading RMSE |
| --- | ---: | ---: |
| Straight and stop | 5.03 mm | 0.0093 rad |
| Turns and reverse | 5.20 mm | 0.0260 rad |
| Loop with asymmetric slip | 83.86 mm | 0.1481 rad |
| Dropout and resume | 12.74 mm | 0.0311 rad |

The timing report includes host p50, p95, p99 and maximum update time. The memory field counts persistent numeric arrays and excludes Python and temporary allocation overhead. These runs freeze a software reference. Physical accuracy, board timing and approval of the embedded estimator remain open.

## O1 fixed-size float32 kernel

On a Linux host with a C compiler and NumPy, compare the C kernel with the frozen reference:

```sh
python -m scripts.float32_ekf_replay --traces odometry-traces.json --reference odometry-f64.json
```

The kernel uses integer encoder degrees, integer gyro microradians per second and 64-bit microsecond timestamps. It subtracts timestamps before converting intervals to float32. Wheel deltas use the signed difference modulo 2³², with less than half the counter range between usable samples. The rollover replay offsets the transmitted encoder counts on the unchanged turn-and-reverse trajectory. It checks both directions on both wheels against the original float64 estimates. The estimator and its matrix scratch storage are fixed-size. The benchmark reports the size of that state and verifies the wheel decisions, measurement ages, position, yaw, velocity and covariance against the existing F2 tolerances. It also checks symmetric positive semidefinite covariance and rejects a repeated timestamp.

All four frozen trajectories passed. A continuous 32-loop stress run covered 63,968 updates and 639.67 simulated seconds from a timestamp above the exact integer range of float64. Its maximum position difference was 0.069 mm, with zero wheel or freshness disagreements and zero covariance failures. Host timings include the Python foreign function call. The rollover replay passed all 736 updates, with zero wheel or freshness disagreements, zero covariance failures and less than 0.001 mm maximum position difference against the unchanged reference.

Two additional replays inject an outlier into the wheel-only observation and a joint yaw disagreement immediately before gyro loss. The rejected yaw contributes zero rotation to the next prediction in both precisions. After a subsequent valid wheel-only turn, the next prediction advances by 0.03491 rad in each case. The four frozen float64 trajectories reproduce byte for byte with this rejection behavior.

ESP-IDF 5.5.6's Xtensa compiler produced a 2,381-byte object at `-O2` with floating-point contraction disabled. A standalone ESP32 application replayed all 4,466 frozen observations in Espressif QEMU 9.2.2. It had zero wheel or freshness disagreements, stayed within the frozen tolerances and reported 408 bytes of persistent state, the same size as on the host. The opt-in odometry Core build also exercise the same kernel against live emulated encoder pairs. Board deadlines, end-to-end profiling and estimator admission still require revision 1.0 qualification. [Live odometry trial](../firmware/core/README.md#c5-live-odometry-trial)

## Adaptive quaternion replay

Run `python -m scripts.fusion_replay --verify` to compare the adaptive and fixed-noise ESKF on identical seeded 3D inputs. The simulator scores against the generated trajectory. The filter only sees wheel increments, gyro, accelerometer and validity cues. The disturbed runs include missed samples, an accelerometer disturbance, and separate cases of moving slip and spinning wheels on a nearly stalled chassis.

The table reports median RMSE over six reserved synthetic seeds. It gives separate results for translation and full quaternion orientation because rejecting wheel motion improves the stalled case and can hide real displacement during moving slip.

| Scenario | Position RMSE fixed → adaptive | Orientation RMSE fixed → adaptive |
| --- | ---: | ---: |
| Nominal | 2.30 → 2.30 cm | 1.00 → 1.00° |
| Moving slip | 49.40 → 50.33 cm | 0.53 → 0.75° |
| Spinning wheels, nearly stalled chassis | 49.25 → 19.51 cm | 0.58 → 0.73° |

Fast Anything 3.0.0 scan `mxp1u1jd-7664f3f82f` reproduced the acceptance output exactly for those seeds. Whole-workload verification `mxp1pp10-d55484bd4f/a1` compared the adaptive estimator before and after eliminating repeated rotation and covariance matrix construction. In 9,600 prediction windows and 4,800 gravity observations, the median fell from 765 to 636 ms. The 95% speedup interval was 1.134–1.246×. Verification required exact sampled quaternion, position, covariance and health digests and passed the estimator unit tests.

These runs cover the host reference. Promotion to the live estimator requires target CPU/deadline measurements and synchronized physical truth, especially for moving slip and acceleration.
