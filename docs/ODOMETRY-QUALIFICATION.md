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

## F3 accelerometer cues

`python -m scripts.inertial_cues --traces odometry-traces.json` replays the frozen F2 trace with synthetic body-frame specific force. It derives translational acceleration from simulator truth for the sensor fixture, then adds gravity, roll, impulses and independent noise. The detector sees the noisy IMU and encoder observations. It uses fresh wheel feedback and a 150 ms dwell for stationary evidence. Stationary flags serve diagnostics. The estimator does not integrate acceleration into velocity or position. Tilt, recent impact and slip flags can multiply wheel measurement covariance in the experiment.

The promotion requirement is at least 90% precision for every cue that changes uncertainty, at least 10% lower slip-loop position RMSE than the frozen F2 reference, and at most 5 mm of position RMSE increase on the other held-out paths.

| Cue | Held-out precision | Held-out recall |
| --- | ---: | ---: |
| Stationary | 100% | 9.7% |
| Tilt | 100% | 100% |
| Impact | 100% | 100% |
| Slip | 29.0% | 5.7% |

The combined arm reduced slip-loop position RMSE from 83.86 mm to 38.30 mm, but its slip trigger missed the reliability gate. The tilt/impact-only arm scored 84.11 mm on that loop. Both arms remain experimental. The unmodified F2 reference reproduced byte for byte with the optional noise multiplier disabled. Physical IMU axes, calibration, cue reliability and timing remain open.

## F4–F5 surveyed map corrections

`python -m scripts.surveyed_corrections --traces odometry-traces.json --reference odometry-f64.json` replays the frozen F2 estimates against a separate simulated survey. The matcher sees beam geometry, echo quality and four calibrated reflectance readings. The scorer uses the hidden source identity of each observation to detect both unsurveyed returns and matches to the wrong surveyed feature. The candidate updates an optional map translation and leaves local odometry continuous.

The held-out trajectory gate requires at least 15% lower slip-loop position RMSE, at most 10 mm of extra RMSE on each other path, and zero accepted wrong associations.

| Arm | Slip-loop position RMSE | Wrong associations across the four runs |
| --- | ---: | --- |
| Frozen F2 odometry | 83.86 mm | No map associations |
| Sonar | 40.89 mm | 2 wrong surveyed walls |
| Quad RGB | 80.39 mm | 2 false markers |
| Sonar and Quad RGB | 37.03 mm | 2 wrong surveyed walls and 1 false marker |

All three candidates failed the held-out gate. The explicit ambiguity checks rejected equidistant walls and duplicate marker codes. A separate unsurveyed echo with plausible range and quality was accepted as the surveyed wall. Range and quality alone could not distinguish that echo. Physical calibration and independent evidence for feature identity remain open.

## F6 acoustic diagnostic trial

The opt-in board-services witness measures peak magnitude, sum of squared samples and full-scale sample count from I²S DMA input. Synthetic impulse and sustained waveforms with equal RMS amplitude produce different peaks on both toolchains. The standalone witness exports aggregate diagnostics and keeps PCM in RAM. Any acoustic observation used for pose would require repeatable, independent validation. [Board-services witness](../firmware/feasibility/board_services/README.md#native-peripherals-and-rtc-timer-in-esp-emulator)

## O1 fixed-size float32 kernel

On a Linux host with a C compiler and NumPy, compare the C kernel with the frozen reference:

```sh
python -m scripts.float32_ekf_replay --traces odometry-traces.json --reference odometry-f64.json
```

The kernel uses integer encoder degrees, integer gyro microradians per second and 64-bit microsecond timestamps. It subtracts timestamps before converting intervals to float32. Wheel deltas use the signed difference modulo 2³², with less than half the counter range between usable samples. The rollover replay offsets the transmitted encoder counts on the unchanged turn-and-reverse trajectory. It checks both directions on both wheels against the original float64 estimates. The estimator and its matrix scratch storage are fixed-size. The benchmark reports the size of that state and verifies the wheel decisions, measurement ages, position, yaw, velocity and covariance against the existing F2 tolerances. It also checks symmetric positive semidefinite covariance and rejects a repeated timestamp.

All four frozen trajectories passed. A continuous 32-loop stress run covered 63,968 updates and 639.67 simulated seconds from a timestamp above the exact integer range of float64. Its maximum position difference was 0.069 mm, with zero wheel or freshness disagreements and zero covariance failures. Host timings include the Python foreign function call. The rollover replay passed all 736 updates, with zero wheel or freshness disagreements, zero covariance failures and less than 0.001 mm maximum position difference against the unchanged reference.

Two additional replays inject an outlier into the wheel-only observation and a joint yaw disagreement immediately before gyro loss. The rejected yaw contributes zero rotation to the next prediction in both precisions. After a subsequent valid wheel-only turn, the next prediction advances by 0.03491 rad in each case. The four frozen float64 trajectories reproduce byte for byte with this rejection behavior.

ESP-IDF 5.5.6's Xtensa compiler produced a 2,381-byte object at `-O2` with floating-point contraction disabled. A standalone ESP32 application replayed all 4,466 frozen observations in Espressif QEMU 9.2.2. It had zero wheel or freshness disagreements, stayed within the frozen tolerances and reported 408 bytes of persistent state, the same size as on the host. The opt-in Core placement builds also exercise the same kernel against live emulated encoder pairs. Board deadlines, end-to-end profiling and estimator admission still require revision 1.0 qualification. [Live odometry trial](../firmware/core/README.md#c5-live-odometry-trial)
