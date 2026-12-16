# IMU contact detection (passive, first slice)

Contact with an obstacle the sonar did not report: a thin leg, glass, a soft or angled surface, something below the sonar cone, a reversing
robot, a hit while the sonar had no echo. This slice is a **passive, opt-in, fixed-memory native detector qualified by host replay**. It does not
steer, does not stop, does not touch the motion authority and is not wired into the firmware yet (see [Status](#status-and-next-steps)). Nothing
here is hardware evidence: the pulse shapes, the stiffness of the bumper and the real chip noise are assumptions until a supervised impact
session measures them.

## Design

`firmware/core/contact_logic.c/.h` is pure float C, same style as `attitude_logic.c` and the planned `stuck_logic.c`: one state struct
(`contact_t`, 1008 bytes with a 32-sample ring, no allocation), no clock, no RTOS, no libm, no logging. The caller feeds one IMU sample per call
at the IMU rate (200 Hz, `contact_step`) and gets an event back on the sample that confirms a contact.

| input per sample | source on the robot |
|---|---|
| linear acceleration `ax, ay, az`, m/s^2, body FLU, gravity removed | chip sample minus `G * up`, `up` = the fused attitude's gravity vector (`attitude_t gx, gy, gz`) |
| `up` (for the tilt check), `gz` yaw rate | attitude filter, gyro |
| `cmd_v, cmd_w` | the command the motion authority applies |
| `wheel_v, wheel_w`, `wheel_fresh` | estimator wheel pair (50 Hz, held between pairs) |
| `sonar_m`, `sonar_age_s` | last forward range, no echo = 0 |

Detection (one pulse state machine):

1. **Direction.** The travel direction is the sign of the wheel speed above `CONTACT_V_MIN_MPS` (0.06 m/s); below it there is no direction and nothing
   can be hit (turning in place, standing). The direction latches while a pulse runs because the wheels stall in a real contact.
2. **Pulse.** `a_d = -dir * ax` is the deceleration opposing the travel (a forward hit gives positive `a_d`, a rear hit while reversing too).
   A 2-sample one-pole `a_f` starts a pulse when it passes `thr = clamp(5 * 1.25 * mean|a_d - a_f|, 2.0, 3.0) m/s^2`: the running vibration level
   raises the threshold on rough floors, never above 3.0 so a detector remains, never below 2.0.
3. **Confirm.** The pulse is a contact when `a_f >= thr` for 3 samples (15 ms, the width of an impulse after the chip's 42 Hz low-pass) and the velocity
   loss integrated since the onset reaches `max(0.05 m/s, 0.5 * speed before) + 1.5 * (command reduction toward the travel in the last 0.5 s)`.
   The last term is the explanation by the command: a stop or reversal that the command asked for explains its deceleration (the body lags and overshoots
   the command, hence the gain 1.5 and the 0.5 s window against the 0.08 to 0.15 s motor lag); a robot that is still told to drive on and loses its speed
   has an unexplained loss. A pulse that does not reach it within 0.3 s, or that falls below 40 % of the threshold for 4 samples, is dropped (`REJ_DV`, `REJ_COMMAND`).
4. **Floor seam / bump.** A vertical peak above 0.8 of the travel-axis peak drops the pulse (`REJ_VERTICAL`); seams and cables are vertical dominant
   and give back what they took (the dv rule also removes the short ones).
5. **Pickup.** Tilt of the gravity vector more than 8 degrees from a 3 s reference for 60 ms, or a 50 ms low-pass of the vertical acceleration
   above 2.5 m/s^2 (clamped at 6 so one aliased sample is not a lift), holds the detector off for 0.5 s (0.2 s for the vertical case). Optional
   `confirm_s` (default 0, the replay sweeps 0.15) delays an event and drops it if a lift follows: a hand grab decelerates the body before the lift shows.
6. **Output** `contact_event_t`: onset and detection time, direction (front, rear, and left/right from the yaw-rate excursion against the wheel yaw rate,
   at 0.25 rad/s; a hit on the left front corner turns the robot counter-clockwise), peak deceleration, steepest rise (jerk), velocity loss, speed before,
   yaw kick, confidence 0.45 to 1 (peak over threshold, velocity loss over need, vertical share), the sonar range and the sonar state:
   `NEAR` (valid, at most 0.30 m: the obstacle was expected), `FAR` (valid and farther: **the sonar missed it**), `ABSENT` (no echo), `STALE` (older than 0.3 s),
   `NA` (rear contact, the sonar looks forward). One event per contact (0.5 s refractory). `contact_stats_t` carries the event counter, the last event and a
   count per rejection reason.

### Thresholds and where they come from

| constant | value | derivation |
|---|---|---|
| `CONTACT_A_MIN` | 2.0 m/s^2 | Gazebo accelerate-then-cruise transitions pitch the body 7 degrees and the attitude filter lags: gravity removal leaves a 1.3 m/s^2 false deceleration for 0.1 s (seen at A_MIN 1.2 in `controller-office-adaptive-grip-821`). Weakest replayed contact peak: 2.7 m/s^2 (0.2 m/s into a 120 ms soft obstacle), 4.6 m/s^2 for hard hits at 0.1 m/s. |
| vibration gain 5, cap 3.0 | | office floor noise (0.1 m/s^2 mean abs) stays at the 2.0 floor; heavy-tailed gravel (Student-t, 0.45 m/s^2 scale plus stones) lifts it to the cap |
| persistence 3 samples | 15 ms | impulse width after the 2nd-order 42 Hz low-pass is 8 to 25 ms; single stone samples (1 to 2 samples) fail it |
| `CONTACT_DV_ABS`, `DV_REL` | 0.05 m/s, 0.5 | hits at 0.1 m/s (even oblique 30 degrees) lose 0.084 to 0.11 m/s; the first values tried (0.035, 0.3) gave 16 gravel false events (4.0/min) instead of 7; 0.5 of the speed keeps 0.4 m/s seams and bumps (loss 0.02 to 0.05) out |
| command window 0.5 s, gain 1.5 | | motor lag 0.08 s in the simulation, 150 ms stop latency of the simulated shield; gain 1 let the controller-limited stops in front of the Gazebo wall (3 m/s^2, 0.6 to 0.77 m/s lost) through |
| `CONTACT_SAT_MS2` 18, weight 2 | | the chip range is 19.6 m/s^2 (see below); a clipped sample hides area, the weight is a lower-bound assumption |
| tilt 8 degrees for 60 ms, hold 0.5 s | | pickups tilt 25 to 45 degrees within 0.4 s; the hit itself swings the attitude estimate for one or two windows, so the tilt must persist; Gazebo chock climbs reach 30 degrees; a 1 s hold swallowed a wall contact 1.5 s after a chock climb |

## Replay qualification

`python3 scripts/contact_qualify.py [--gazebo ~/.cache/openmbot-gazebo] [--confirm 0.15] [--json out.json]` builds `contact_logic.c` and
`attitude_logic.c` into `tests/contact_host.c` (the real attitude filter produces the gravity vector from 5-sample windows, like `estimation.c`) and
replays labelled streams; `tests/test_contact.py` pins the summary (`tests/fixtures/contact_qualification*.json`). A contact counts as detected when
an event falls within -50 ms to +600 ms of the truth contact; latency is detection minus truth. Every other event is a false event. The host `IMPACT`
rule of `sensor_events.py` (IMU-only branch: impulses against a 7-sample running median, 0.25 g, 120 ms refractory) runs on the same samples at 200 Hz
and at the 50 Hz telemetry rate. Its normal design pairs the IMU impulse with an audio onset; without audio it is a bare impulse counter, so its false
rate here is the cost of dropping the audio, not a verdict on the audio fusion.

### Synthetic corpus (`openmbot/contact_synth.py`, 184 clips, 17.6 min of negatives, seeds fixed)

200 Hz accelerometer (2nd-order 42 Hz low-pass like the chip), gyro, command, 50 Hz wheel speed, 10 Hz sonar. Contacts: frontal and 30 degree oblique,
0.1 to 0.4 m/s, sonar `near` (tracks the obstacle), `far` (sees only a wall at 1.5 m: the obstacle was missed), `absent` (no echo), four seeds each;
rear contact while reversing at 0.1 to 0.3 m/s; frontal on rough gravel at 0.2 and 0.4 m/s; a soft obstacle (120 ms contact). Negatives: tile seams and
cables every 0.5 to 0.9 s at 0.1 to 0.4 m/s, rough gravel at 0.1 to 0.4 m/s, hard stops, hard reversals and ramped stops at 0.1 to 0.4 m/s, pickup while
driving and standing, turning in place and arcs, split traction.

| scenario | clips | minutes | contacts | detected | missed | false events | FP/min | latency ms min/med/max | IMPACT 200 Hz detected / false (rate) | IMPACT 50 Hz detected / false (rate) |
|---|---|---|---|---|---|---|---|---|---|---|
| braking_ramp | 8 | 1.87 | 0 | 0 | 0 | 0 | 0.0 | - | 0 / 0 (0.0/min) | 0 / 0 (0.0/min) |
| braking_reversal | 8 | 1.87 | 0 | 0 | 0 | 0 | 0.0 | - | 0 / 0 (0.0/min) | 0 / 6 (3.22/min) |
| braking_stop | 8 | 1.87 | 0 | 0 | 0 | 0 | 0.0 | - | 0 / 0 (0.0/min) | 0 / 0 (0.0/min) |
| bump | 8 | 2.67 | 0 | 0 | 0 | 0 | 0.0 | - | 0 / 208 (78.02/min) | 0 / 160 (60.02/min) |
| contact_front_frontal_gravel | 8 | 0.67 | 8 | 8 | 0 | 1 | 1.5 | 15 / 15 / 15 | 8 / 74 (111.11/min) | 8 / 48 (72.07/min) |
| contact_front_frontal_office | 48 | 4.0 | 48 | 48 | 0 | 0 | 0.0 | 15 / 15 / 20 | 48 / 0 (0.0/min) | 45 / 0 (0.0/min) |
| contact_front_oblique_office | 48 | 4.0 | 48 | 48 | 0 | 0 | 0.0 | 15 / 15 / 20 | 48 / 0 (0.0/min) | 45 / 0 (0.0/min) |
| contact_rear_frontal_office | 12 | 1.0 | 12 | 12 | 0 | 0 | 0.0 | 15 / 15 / 20 | 12 / 0 (0.0/min) | 12 / 0 (0.0/min) |
| contact_soft | 8 | 0.67 | 8 | 8 | 0 | 0 | 0.0 | 60 / 60 / 60 | 0 / 0 (0.0/min) | 2 / 0 (0.0/min) |
| gravel | 8 | 4.0 | 0 | 0 | 0 | 7 | 1.75 | - | 0 / 384 (96.02/min) | 0 / 228 (57.01/min) |
| pickup | 8 | 1.33 | 0 | 0 | 0 | 2 | 1.5 | - | 0 / 0 (0.0/min) | 0 / 0 (0.0/min) |
| seam | 8 | 2.67 | 0 | 0 | 0 | 0 | 0.0 | - | 0 / 136 (51.01/min) | 0 / 112 (42.01/min) |
| slip | 2 | 0.67 | 0 | 0 | 0 | 0 | 0.0 | - | 0 / 0 (0.0/min) | 0 / 0 (0.0/min) |
| turning | 2 | 0.67 | 0 | 0 | 0 | 0 | 0.0 | - | 0 / 0 (0.0/min) | 0 / 0 (0.0/min) |

By sonar state and speed (all contact clips; `sonar state in event` is what the event itself reported, `NA` = rear contact):

| sonar / speed | clips | detected | median latency ms | sonar state in event | IMPACT 200 Hz | IMPACT 50 Hz |
|---|---|---|---|---|---|---|
| absent/0.1 | 8 | 8 | 20 | {'ABSENT': 8} | 8 | 6 |
| absent/0.2 | 8 | 8 | 15 | {'ABSENT': 8} | 8 | 8 |
| absent/0.3 | 8 | 8 | 15 | {'ABSENT': 8} | 8 | 8 |
| absent/0.4 | 8 | 8 | 15 | {'ABSENT': 8} | 8 | 8 |
| far/0.1 | 12 | 12 | 20 | {'FAR': 8, 'NA': 4} | 12 | 10 |
| far/0.2 | 20 | 20 | 15 | {'FAR': 16, 'NA': 4} | 16 | 16 |
| far/0.3 | 12 | 12 | 15 | {'FAR': 8, 'NA': 4} | 12 | 12 |
| far/0.4 | 16 | 16 | 15 | {'FAR': 16} | 12 | 14 |
| near/0.1 | 8 | 8 | 20 | {'NEAR': 8} | 8 | 6 |
| near/0.2 | 8 | 8 | 15 | {'NEAR': 8} | 8 | 8 |
| near/0.3 | 8 | 8 | 15 | {'NEAR': 8} | 8 | 8 |
| near/0.4 | 8 | 8 | 15 | {'NEAR': 8} | 8 | 8 |

Confusion at clip level (contact clips detected / missed, negative clips with / without an event) and false events per minute of negatives:

| detector | contact detected | contact missed | negative clips with event | negative clips quiet | false events | per minute (17.6 min) |
|---|---|---|---|---|---|---|
| `contact_logic` | 124 | 0 | 5 | 55 | 9 | 0.51 |
| `confirm_s = 0.15` | 124 | 0 | 3 | 57 | 7 | 0.40 |
| host IMPACT 200 Hz | 116 | 8 | 24 | 36 | 728 | 41.4 |
| host IMPACT 50 Hz | 112 | 12 | 26 | 34 | 506 | 28.8 |

Missed by IMPACT: the soft obstacle (a 120 ms deceleration has no impulse) and the 0.1 m/s hits at 50 Hz. The 9 false events of the detector are 7 on rough gravel
(six of them at 0.1 m/s, where one stone's velocity loss is 0.06 to 0.11 m/s against a 0.1 m/s hit's 0.084 to 0.11) and 2 pickups while driving (the hand-grab
deceleration comes before the lift; `confirm_s = 0.15` removes both, at 165 ms latency).

### Gazebo traces (`~/.cache/openmbot-gazebo`, 84 files, 270 limit-trial segments, 13.0 min of negatives)

Full 200 Hz IMU, 50 Hz wheels, commands (the motor targets the controllers applied), sonar. Every segment is replayed inside its whole trace (the attitude
filter and the lift reference warm up like on the robot): full throttle, 360 degree spin, hard corners, split traction, small obstacles, chock climb, tip
recovery, wall approach. A wall approach of an uncontrolled run ends in the front wall: truth = the front face reaching `x = 1.3935 m`. The adaptive and
compensated controller runs stop the robot 0.11 to 0.15 m before the wall (negatives: a hard controller-commanded stop). The chock climb (a wheel climbing a
low obstacle) is reported, not scored.

**Range limit found here:** the IMU driver never writes `ACCEL_CONFIG`, so the chip stays at the register's reset value, +/-2 g (19.6 m/s^2, `accel_lsb_per_g` 16384; the driver reads it back and does not write it). Every replayed accelerometer sample is clipped to that range (synthetic and Gazebo). A 0.64 m/s wall stop through the 42 Hz low-pass peaks at 40 to 47 m/s^2, so two or three samples saturate and the velocity loss is under-counted by 2 to 3 times; without the saturation rule below the replay detects 5 of 8 wall contacts instead of 7. A sample at or above 18 m/s^2 therefore counts twice in the velocity loss (`CONTACT_SAT_WEIGHT`, an assumption, not a measurement). Setting the chip to +/-8 g is the real fix and is listed under next steps.

**Fidelity limit found here:** the Gazebo IMU samples the 1 kHz physics instantaneously (no 42 Hz low-pass), so a rigid wall stop that lasts a millisecond
falls between 5 ms samples (and a sample that does catch it is clipped, below): the raw replay finds none of the eight wall contacts. `gazebo_wall_lowpass` replaces the aliased samples around the contact by the truth
velocity loss (0.64 to 0.65 m/s) through the chip's low-pass (1 kHz grid, 2nd-order 42 Hz); everything else is the raw trace. The negatives are raw, spiky
samples (conservative for both detectors). The wall speed (0.64 m/s) is above the 0.1 to 0.4 m/s range of the synthetic set.

| scenario | clips | minutes | contacts | detected | missed | false events | FP/min | latency ms min/med/max | IMPACT 200 Hz detected / false (rate) | IMPACT 50 Hz detected / false (rate) |
|---|---|---|---|---|---|---|---|---|---|---|
| gazebo_chock | 26 | 1.04 | 0 | 0 | 0 | 0 | n/a | - | 0 / 52 (49.79/min) | 0 / 39 (37.34/min) |
| gazebo_constant_arc | 12 | 0.65 | 0 | 0 | 0 | 0 | 0.0 | - | 0 / 38 (58.76/min) | 0 / 36 (55.67/min) |
| gazebo_full_throttle | 31 | 2.05 | 0 | 0 | 0 | 1 | 0.49 | - | 0 / 128 (62.53/min) | 0 / 118 (57.64/min) |
| gazebo_hard_corners | 41 | 2.31 | 0 | 0 | 0 | 0 | 0.0 | - | 0 / 122 (52.83/min) | 0 / 127 (54.99/min) |
| gazebo_normal | 2 | 0.15 | 0 | 0 | 0 | 0 | 0.0 | - | 0 / 8 (52.42/min) | 0 / 11 (72.08/min) |
| gazebo_slick | 2 | 0.15 | 0 | 0 | 0 | 0 | 0.0 | - | 0 / 3 (20.44/min) | 0 / 1 (6.81/min) |
| gazebo_small_obstacles | 25 | 1.38 | 0 | 0 | 0 | 0 | 0.0 | - | 0 / 196 (141.85/min) | 0 / 195 (141.13/min) |
| gazebo_spin_360 | 25 | 1.38 | 0 | 0 | 0 | 0 | 0.0 | - | 0 / 53 (38.44/min) | 0 / 37 (26.84/min) |
| gazebo_split_traction | 45 | 2.04 | 0 | 0 | 0 | 0 | 0.0 | - | 0 / 71 (34.81/min) | 0 / 47 (23.04/min) |
| gazebo_tip_recovery | 25 | 1.47 | 0 | 0 | 0 | 0 | 0.0 | - | 0 / 105 (71.66/min) | 0 / 104 (70.98/min) |
| gazebo_wall_lowpass | 8 | 0.5 | 8 | 7 | 1 | 1 | 2.0 | 10 / 11 / 14 | 8 / 20 (39.93/min) | 8 / 22 (43.93/min) |
| gazebo_wall_raw_samples | 8 | 0.5 | 8 | 0 | 8 | 1 | 2.0 | - | 2 / 20 (39.93/min) | 1 / 22 (43.93/min) |
| gazebo_wall_stopped_by_controller | 8 | 0.5 | 0 | 0 | 0 | 0 | 0.0 | - | 0 / 17 (33.93/min) | 0 / 15 (29.94/min) |

Seven of eight reconstructed wall contacts are detected 10 to 14 ms after the truth contact (peak 42 to 47 m/s^2, confidence 1.0). The sonar state is `ABSENT` in all of them: the simulated
sonar reports no echo (NaN) once the wall is inside its minimum range, so a wall contact is exactly the case where the range says nothing. The eighth
(`controller-gravel-profile-821`) hits while spinning at 4 rad/s: the event (peak 11 m/s^2, front left) comes 98 ms before the front-face criterion (an oblique corner touch),
outside the matching window, so it scores as one miss plus one false event on that clip. The single false event on the negatives is the launch of a full-throttle run (peak 5.8 m/s^2, `controller-office-direct-821`). Confusion over the whole set: contacts 7 detected / 1 missed (of 8), negatives 227 quiet / 1 with an event
(13.0 min, one event: 0.08/min); the chock climbs, chosen as not scored, produced no event; host IMPACT 200 Hz: 8 / 0 and 793 false events (61/min), 226 of 228 negative segments with an event.

### Minimum peak deceleration (what a stricter consumer could use)

| minimum peak | synthetic contacts kept (of 124) | synthetic false events (/min) | Gazebo wall kept (of 8) | Gazebo false events |
|---|---|---|---|---|
| none (2.0 to 3.0) | 124 | 9 (0.51) | 7 | 1 |
| 3 m/s^2 | 120 | 8 (0.45) | 7 | 1 |
| 4 m/s^2 | 120 | 4 (0.23) | 7 | 1 |
| 6 m/s^2 | 104 | 2 (0.11) | 7 | 0 |
| 10 m/s^2 | 79 | 0 (0) | 7 | 0 |

## Performance pass

The detector sits on the 200 Hz IMU data path, so the tick was reviewed for device syncs, per-item loops, allocation and divides:
the one-pole gains are cached per sample period (the 8 divides run only when `dt` changes; at 200 Hz never), the tilt test compares `1 - cos` against a series constant
instead of calling libm, the pulse onset is an at-most-12-sample walk back through the ring and only runs when a pulse starts, `contact_stats_t` is plain counters.
Micro-benchmark (`tests/contact_host.c`, host `gcc -O2`, mean over 2 million calls): **10 ns per tick** on a driving stream with a pulse every 2 s and
**12 ns** with a pulse every 100 ms (pulse start, onset walk and confirm constantly). The ESP32-S3 number is not measured: roughly 150 float operations and
30 branches per tick is below 1000 cycles, about 4 microseconds at 240 MHz, 0.1 % of a core at 200 Hz (an estimate, to be measured with the hardware timer when it is wired).
`tests/test_contact.py` pins the host cost (400 ns idle / 600 ns busy as a structural-regression guard) and has a static guard: no allocation, blocking call, logging, ESP-IDF or
MicroPython call, libm function, mutable file-scope state or unbounded loop in `contact_logic.c`.

Latency on the robot adds what the replay does not model: the chip FIFO is drained every 20 ms in batches, so an event is stamped with the sample time but arrives up to
20 ms later (15 to 35 ms in total from impact to event). The existing wheel stall rule (`motion_stall.h`) disarms a moving wheel after 220 ms without progress (450 ms from
standstill), so the contact event is roughly 200 ms earlier than the stall rule for a wall that stops the wheels, and only differs by that much.

## Accelerometer range (+/-8 g)

`drivers/imu.c` writes `ACCEL_CONFIG` (0x1C) = 0x10 (AFS_SEL 2, +/-8 g, 4096 LSB/g) next to `GYRO_CONFIG` in `configure()`; before, the register kept its reset value
+/-2 g (16384 LSB/g) and a wall stop clipped for two or three samples. `accel_lsb_per_g` is derived from the read-back register, so every consumer follows without a
change: `estimation.c` (`imu_window`, `attitude_pass`: window means in g), `selftest.c` (mg values), `native_mavlink.c` (SCALED_IMU in mG), `imu_burst_check.h` and `one_g()`
(they divide by the scale). `contact_feed.c` sets the detector's saturation level to 92 % of the full scale it reads from the same value (18 m/s^2 at +/-2 g, 72 at +/-8 g).
Trade-off: one count is 4 times larger (0.24 mg instead of 0.06 mg, 2.4 mm/s^2). The chip's own noise at the 44 Hz filter is about 2 mg rms, so the quantisation
step stays below the noise floor and the rest tests (`REST_ACCEL_BAND_G` 0.06 g, `REST_ACCEL_SPREAD_G` 0.04 g) and the 2 m/s^2 detection threshold (800 counts) are unaffected;
the fixed count tolerances of the burst self-check (1500 and 600 counts) become four times looser in g. The wake-on-motion threshold register is in mg (4 mg LSB) and
does not depend on the range. **Not measured on hardware:** the 1 g rest reading at 4096 LSB/g, the noise at the new range, and the self-test limits; check
`openmbot_imu_read()` `accel_cfg == 0x10`, `accel_lsb_per_g == 4096` and a rest norm near 1 g before the first impact session. The change is its own commit
(`tests/test_imu_accel_range.py`) and can be dropped on its own: the detector then runs at +/-2 g with the saturation rule.

## Build flag and tests

`OPENMBOT_CONTACT=1` in the environment (build script: `OPENMBOT_CONTACT=1 scripts/build_firmware.sh ...`) adds `contact_logic.c` and the definition; the default build is unchanged
(`tests/test_contact.py` configures the CMake file with and without the flag and checks that no other firmware source mentions the detector).

```
python3 -m pytest -q tests/test_contact.py        # C strict build, labelled pulses, pinned replay summaries, flag guard, perf guard
python3 scripts/contact_qualify.py --gazebo ~/.cache/openmbot-gazebo
```

## Stop recommendation

**Not yet; and when, only a limited one.** The replay supports a *candidate* rule, not a decision: 124/124 synthetic and 7/8 Gazebo contacts at 10 to 20 ms, 0.5/min synthetic and
0.08/min Gazebo false events, no event on seams, bumps, braking, reversal, turning, split traction. But every positive is simulated, the synthetic ones by the same hands that
wrote the detector, the Gazebo wall needed a reconstructed impulse, and the real bumper, chip noise, FIFO timing and gravity-estimate lag are unknown. The sonar state does not
change detection, only the label: 100 % of contacts are found with the sonar `NEAR`, `FAR` and `ABSENT` at equal latency, so `FAR` / `ABSENT` events are exactly the cases the sonar
stop cannot cover.

A stop adds little on its own: the robot has already stopped against a wall and the wheel stall rule disarms about 200 ms later; the gain is the first 200 ms of pushing, more when
the obstacle moves or yields (a cable, a cushion, a pet). For a later increment, if a physical session confirms the signature:

- stop (zero command, hold 1 s, same authority and expiry as today), no reversal, no steering, forward and reverse travel only, speeds up to 0.4 m/s;
- require `peak_decel >= 4 m/s^2` (replay: 120/124 synthetic and 7/8 Gazebo contacts at 0.23/min and 0.08/min false events; the four soft 0.2 m/s obstacles at 2.7 to 2.8 m/s^2 would be left to the stall rule; the confidence value does not separate hits from false events: 0.66 to 1.0 against 0.70 to 0.95, so do not gate on it),
  `confirm_s = 0` (a false stop on a pickup is harmless and the 165 ms are not worth it), and ignore events while `STALE` attitude, lifted or tilt is reported;
- a false stop on gravel at 0.1 m/s (1.75/min in the replay) is the cost; measure it on the real floor before enabling anything, and keep a runtime kill switch;
- accept it only after a supervised impact session: hits at 0.1 to 0.4 m/s into a padded and a hard obstacle, frontal and oblique, with the sonar masked, record the raw 200 Hz IMU
  plus wheels and command (the same fields `contact_in_t` takes) and replay them through this script.

## Status and next steps

Done in this slice: the detector, the host harness and replay, the corpus, the pinned qualification, the default-off build flag, this document.
Not done, on purpose:

1. **Firmware wiring.** The estimator only sees 25 ms sums of the IMU (`imu_window`, `attitude_pass`); the detector needs the per-sample stream. The hook is the batch loop of
   `drivers/imu.c` (one `contact_step` per FIFO sample, `up` and wheel/command snapshots from the last estimator publish). It needs an ESP-IDF build and an on-device timing run,
   neither available in this slice.
2. **Telemetry.** A private MAVLink message, proposed `OPENMBOT_CONTACT_EVENT` (id 42280, in the range after the SLAM messages), with the event counter, the last event's time, direction, peak,
   dv, confidence, sonar state and range; plus the Python decoder and test. `contact_stats_t` already carries these fields. `openmbot.xml` and the generated headers are not touched here.
3. **Accelerometer range.** Done in its own commit, see [Accelerometer range](#accelerometer-range-8-g); the 8 g sensitivity still has to be checked against the 1 g rest test on the robot.
4. **Real data.** The impact session above, then recalibration of the six numbers in the threshold table.
5. The pickup case wants the lift detection of the planned handling guard (`origin/feat/handling`) and the slip and lifted states of `origin/feat/stuck-detect` rather than the minimal tilt and vertical rules here.
