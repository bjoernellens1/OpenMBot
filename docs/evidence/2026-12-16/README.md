# December 16 OpenMBot recordings

## Raised-wheel motion stops

The supervised bench used the previously confirmed `0.1.0rc2-cal1` image. The chassis was powered and both wheels were clear of the floor. Authenticated Link TCP commanded 0.12 m/s. The existing MAVLink dashboard provided encoder readings independently of the command session.

| Test | Device stop reason | Encoder settling observed after trigger |
| --- | --- | --- |
| Explicit stop request | Requested stop | 122 ms |
| Setpoints withheld while the Link TCP session stayed active | Lease expired | 240 ms |
| All Link TCP traffic withheld on the command connection | Link lost | 532 ms |
| Command socket closed before the lease expired | Link lost | 175 ms |

Both encoders stayed at their final recorded angles for at least 283 ms in all four trials. The device incremented the expected stop counter once per trial and refused a new drive request without a fresh arm. Times are host-observed, including telemetry delivery and encoder sampling. For the lease and silence trials, the trigger was the start of observation after the final drive acknowledgement and status read. The [encoder traces and request timestamps](raised-wheel-stop.json) carry the timing details.

These are raised-wheel transport and command-authority results for one image. Shield-only expiry when the CyberPi cannot send a stop, stale-packet injection, and loaded floor stopping remain separate physical qualifications. [Physical release checklist](https://github.com/bjoernellens1/OpenMBot/issues/61).

## Physical contact recordings

The board stored raw signed IMU counts with device acquisition timestamps. The export shifts each recording so its first timestamp is zero. It preserves all intervals, including missed polls and jitter. The chip used its hardware anti-aliasing filter and ±2 g accelerometer range. Use 16384 counts/g for acceleration and 65.5 counts/(°/s) for the gyro. The firmware used direct register reads, with effective mean rates of 90.5 Hz at rest and 85.6 Hz around the straight impact.

| Recording | Label and context |
| --- | --- |
| [rest.npz](rest.npz) | Stationary baseline |
| [front.npz](front.npz) | Visually confirmed straight bumper hit |
| [front-oblique.npz](front-oblique.npz) | Visually confirmed right-oblique bumper hit |
| [rear.npz](rear.npz) | Visually confirmed rear bumper hit |
| [pivot-at-wall.npz](pivot-at-wall.npz) | Light pivot with a front corner at the wall. The peak is inconclusive about contact onset. |
| [approach-aborted.npz](approach-aborted.npz) | Negative control from a reverse-arc approach that stopped before the wall |

Open a record using NumPy with pickles disabled.

```python
import numpy as np

with np.load("front.npz", allow_pickle=False) as data:
    rows = data["ring"]
time_s = rows["t_us"] * 1e-6
acceleration_mps2 = rows["a"] * (9.80665 / 16384)
angular_rate_rad_s = np.deg2rad(rows["g"] / 65.5)
```

The other fields contain commanded and wheel-derived linear speed in mm/s and yaw rate in mrad/s, sonar distance and age, and the estimated body gravity direction in units of 1/16384. Flags record attitude validity, wheel freshness, clipping, detector event, host mark and direct acquisition in bits 0 through 5. The recorded command may reach zero before the wheels have settled. The detector was passive.

Firmware source for the raw recorder is `51520a6` on [fix/contact-direct-capture](https://github.com/bjoernellens1/OpenMBot/tree/fix/contact-direct-capture). The image preserved the measured 116.6 mm track and 0.9596 yaw scale of this unit. See the [evidence gallery](../../EVIDENCE.md#raw-imu-and-bumper-contact) for webcam footage and traces.

## Wider-range IMU check

The separate ±8 g image used 4096 counts/g. The stationary IMU measured 4093 counts/g. Use 4096 in the conversion above for these two files. Both trials were sampled by direct register reads.

- [Rear turning impact](rear-turning-8g.npz) reached the wall at about 0.25 m/s measured wheel speed. The strongest raw longitudinal sample was 14,860 counts, or 3.63 g, with no clipping. The detector emitted no event.
- [Aborted rear turning approach](braking-arc-8g.npz) ended short of the wall on video. The detector emitted an event following the onset of deceleration. This is a likely false positive and is kept as a braking comparison.

### Matched hard stops on clear floor

The [forward stop](brake-forward-8g.npz) and [reverse stop](brake-reverse-8g.npz) used the same 0.43 m/s requested speed as the front contact. Encoder speed was 0.438 m/s and −0.407 m/s before the respective commands went to zero. The measured longitudinal peaks were −4.59 and +4.63 m/s². Reverse braking also produced a pitch-rate peak near 170°/s. Neither run caused a detector event. The video verified clearance from the wall during both stops. See the [stop metrics](braking-summary.json). In the [impact-versus-braking comparison](shock-comparison.json), the turning impact exceeded half its peak for one sample, compared with 11 and 17 samples for the forward and reverse hard stops. The direct stream does not resolve a repeatable impact spectrum above its effective bandwidth.

## Other physical results

- [A4-referenced webcam yaw comparison](camera-keypoint-results.json)
- [Calibrated wheel and yaw checks](calibrated-odometry.json)
- [Onboard wall snapshot exports](onboard-slam-wall-cycles.json) and [short baseline revisit](wall-revisit-summary.json)
- [Webcam contact acoustics](contact-acoustic.json) includes a rear bumper contact, a clear-floor stop, and an aborted turn that lost camera tracking. The first two tracks have band-energy excerpts centered on each track's strongest window. They came from separate trials with different approaches. The levels compare those recordings and do not establish an angle- or speed-independent contact threshold.

## Passive impact replay

Run `python scripts/replay_impacts.py` from the repository root with NumPy installed to read these NPZ files and reproduce the development-set results. The passive detector itself uses only the Python standard library. The replay found one impact in each of the four confirmed contact recordings and zero impact events across the five no-contact recordings. The pivot at the wall remains inconclusive and is excluded from scoring.

The detector compares the gravity-compensated horizontal acceleration against a rolling baseline. It requires a short pulse spanning at least two samples, checks the horizontal and vertical responses, retains clipped samples, and discards pulses across acquisition gaps. A confirmed impact with fresh wheel motion marks wheel travel suspect for 0.5 s from detection.

The webcam audio trial and raw IMU captures have separate clocks and no shared raw capture. The audio comparison is included in the replay report as separate evidence. For future paired recordings, the detector can mark an IMU event as corroborated by a nearby audio burst given a verified mapping to the IMU clock with uncertainty at most 20 ms. Impact detection and wheel holds require IMU evidence.

## Simulated data

[Gazebo A-detour, seed 42](gazebo-detour.json) contains the world boxes, arrival metrics and time-stamped ground truth, fused odometry, corrected pose, commands and navigation state. Ground truth was used for scoring.
