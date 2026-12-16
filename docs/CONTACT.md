# IMU contact detection (passive, first slice)

Contact with an obstacle the sonar did not report: a thin leg, glass, a soft or angled surface, something below the sonar cone, a reversing
robot, a hit while the sonar had no echo. This slice is a **passive, opt-in, fixed-memory native detector qualified by host replay**. It does not
steer, does not stop and does not touch the motion authority; it is wired into the firmware behind `OPENMBOT_CONTACT=1` (see [Firmware wiring](#firmware-wiring)). Nothing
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

## Firmware wiring

`OPENMBOT_CONTACT=1` (needs the connected profile; `scripts/build_firmware.sh` with the variable exported, default off, default sources and objects unchanged):

| piece | file | what it does |
|---|---|---|
| per-sample hook | `drivers/imu.c` | in the FIFO batch loop: `contact_feed_begin()` once per burst (device time of the newest sample, tracked period, scales, the motion authority's setpoint word), `contact_feed_sample()` per decoded sample. Direct (100 Hz) mode is not fed. |
| feed | `contact_feed.c` | raw counts to m/s^2, gravity removed with the estimator's `up`; a uniform sample clock slewed toward the burst stamps (the detector needs a monotonic, evenly spaced time; a step over 2.5 ms resets it and is counted in `resyncs`); calls `contact_step`; publishes events |
| context | `estimation.c` | the estimator task publishes `up`, gyro bias, wheel speed, sonar range and stamp in a seqlock (`contact_ctx_t`) on every pass, one writer |
| command | `motion.c` | `openmbot_motion_command_word()`: one aligned read of the published setpoint (linear mm/s, angular mrad/s), 0 without a lease. Read-only; no motion behaviour changes. |
| events | `contact_feed.c` | single-slot seqlock (`contact_wire_event_t`): the IMU task is the only writer, the MAVLink task the only reader; one event per 0.5 s refractory so one slot cannot lose an event, `seq` counts them |

Nothing in the IMU path allocates, logs, locks or blocks (`tests/test_contact_feed.py` lists the forbidden calls and checks the hook, `contact_feed_sample` and the file). The only
per-sample cost is `contact_step` plus the capture push. Host micro-benchmark of the per-sample path as the IMU task runs it (one `begin` per burst of 4, desktop core, gcc -O2): about **13 ns per sample
idle, 15 ns busy (pulse every 100 ms), 16 ns with the capture ring attached**, pinned at 600 / 900 / 1200 ns by `tests/test_contact_feed.py`. The ESP32 figure is not measured; the capture
info reports the measured cycle counts of the real push (max and trigger path) from the first run.

**Detector additions for the wiring.** `contact_event_t.flags`: `CLIPPED` (a raw sample at the chip's full-scale code, or a travel-axis sample above the saturation level, in or up to 0.3 s before the pulse:
`dv` is a lower bound) and `AFTER_LIFT` (a lift or tilt hold ended less than 1 s before the detection: the detector was masked just before this event). The saturation level follows
the chip range (`contact_set_range`, 92 % of full scale: 18 m/s^2 at +/-2 g).

## Telemetry

`OPENMBOT_CONTACT_EVENT`, id **42280** (`firmware/core/mavlink/openmbot.xml`; 42240..42259 are the performance layer, 42260/42261 SLAM, 42280..42299 this feature). Generated with
`python -m pymavlink.tools.mavgen --wire-protocol 2.0` (C and Python3); the existing headers are byte-identical. 39 bytes payload.

| field | meaning |
|---|---|
| `time_us` | device clock (esp_timer) at the pulse onset |
| `seq` | events since boot, 1 for the first: a jump over 1 is lost events, a seq that goes back with an older time is a reboot |
| `direction` | 0 none, 1 front, 2 front left, 3 front right, 4 rear, 5 rear left, 6 rear right |
| `peak_decel` `jerk` `dv` `confidence` | m/s^2, m/s^3, m/s (lower bound when clipped), 0.45..1 (do not gate on it) |
| `sonar_state` `sonar_range` | 0 absent, 1 stale, 2 near, 3 far (the sonar missed it), 4 n/a (rear); range m |
| `speed` | wheel speed before the pulse |
| `flags` | bit0 clipped samples seen, bit1 masked by a lift hold shortly before |

Each new event leaves on the first tick with room (the sender skips a tick whose batch is more than half full); the latest event is then repeated at about 1 Hz for 10 s with the same `seq`,
about 50 B/s at most, last in the tick (lowest priority). Host: `openmbot/contact_wire.py`; `MavlinkRobot.contact_events()` returns each event once (deduplicated by `(seq, time_us)`, with
`missed_before`, a `boot` counter that increments on a robot restart and on a device clock restart, and `host_s` when the clock is synchronised); `contact_latest` is the newest. Tests: `tests/test_contact_wire.py`.

```python
for e in robot.contact_events():
    print(e.boot, e.seq, e.direction, e.peak_decel, e.sonar_state, e.clipped)
```

## Capture (raw IMU ring, frozen windows, export)

For the supervised impact session the firmware keeps the raw stream so the detector can be re-run and recalibrated offline.

* **Record**: 40 bytes per IMU sample, taken before any aggregation: device time, raw accel and gyro counts, and the context the detector used (command, wheel speed, sonar range and age, gravity vector, flags up-valid / wheel-fresh / clipped / event / mark).
* **Ring**: 9000 records = **45 s at 200 Hz = 360 000 bytes in PSRAM**, circular, written only by the IMU task. **Frozen windows**: 4 x 400 records (1 s before the trigger sample, 1 s after) = 64 000 bytes, taken on every contact event and every host mark.
  A trigger does not copy in the IMU task: it only records the trigger; the 200 pre-trigger records are copied from the ring at most 8 per later sample (`CAP_COPY_PER_SAMPLE`, 25 samples). A trigger while a window is still filling is counted (`trigger_dropped`); reusing a ready window is counted (`slot_overwrites`).
  PSRAM total 424 000 bytes, internal RAM about 3.5 kB (state and the larger OTA reply buffer). Allocation happens once in `openmbot_imu_start()`; a failed allocation frees what was allocated and leaves the capture detached with a status the export reports.
* **Export**: three ops on the authenticated OTA/Link TCP session (port 7448, the key of `scripts/ota_wifi.py`): `0x20` info, `0x21` read (24 records per reply, at least 2 ms apart), `0x22` mark. Info and read are refused with "robot is armed or in maintenance"
  while a motion lease is active or a drive is published, so they never contend with control or pose streaming; mark (a length-checked request) is one atomic flag and is allowed at any time (the freeze happens on the next IMU sample).
  Every window reply carries the window's identity (the trigger sequence assigned at the freeze and different on every reuse) and the request names the identity the reader expects: a reused window answers "overwritten".
* **Host**: `scripts/contact_capture_read.py --host IP --key KEY --out PREFIX [--jsonl]` writes `PREFIX.npz` (`ring`, `slot0..3` as structured arrays of `openmbot.contact_capture.RECORD`), `PREFIX.manifest.json`
  (image sha prefix, device time and `boot_epoch_host_s`, sample rate, clipped count, gaps, ring chunks and windows lost during the read, trigger counters, timing block) and optionally JSONL. `--mark` only requests a window. A window is kept only if every chunk and the info before and after carry the same identity; otherwise it is discarded and counted in `slots_overwritten_during_export`.
* **Timing evidence** in the info (`manifest["timing"]`): cycle counts of the producer (`push_max`, `trigger_last`, `trigger_max`, `copy_max_records`, with `tick_hz`), the arrival interval of the FIFO bursts (min / max / mean, nominal 20 000 us) and the stamp error of the bursts against the sample grid (min / max / mean abs, us) with the sample count and `resyncs`.
* **Offline labelling and scoring**: `scripts/contact_label.py template|label|score|candidates CAP.npz [LABELS.csv]`. `template` writes one empty row per candidate (detector events and host IMPACT pulses); `label` plots each candidate (accel, gyro, wheel, command, sonar) and takes keys
  `c` contact (click the onset), `s` seam, `b` cable, `h` hard stop, `r` reversal, `t` turn, `p` pickup, `o` other, `n` skip, `q` quit; the CSV can also be edited by hand (`kind` contact or negative, `group`, `t0`, `t1`, `truth` onset in s). `score` runs `contact_logic` and the host IMPACT rule over the capture and prints the table of `scripts/contact_qualify.py`.
  The accelerometer scale is inferred from the rest norm unless `--accel-lsb` is given. Tests: `tests/test_contact_capture.py`, `tests/test_contact_label.py`.

### Stationary capture smoke (robot stopped and disarmed; the owner installs the image on the inactive OTA slot)

The capture also records direct-register reads. They carry the device read timestamp and a direct-source flag. Check
`direct_samples` and `source_switches` in the manifest alongside the measured rate. Direct polling usually delivers about
100 Hz, and the 400-record trigger window then spans about four seconds. Keep direct and FIFO trials distinguishable in replay.

1. Install the app-only image with the usual OTA path on the inactive slot and boot it. Confirm the link and `openmbot_imu_read()`: `ok`, `rate_hz` near 200, `accel_lsb_per_g` 16384 (the +/-8 g change is a separate commit and not in this image).
2. Leave the robot flat, stopped, disarmed. Watch telemetry for 60 s: `contact_events()` must stay empty (no 42280 at rest) and the existing streams (odometry, IMU, sonar) must look as before.
3. `scripts/contact_capture_read.py --host IP --key KEY --mark`; wait 3 s; then `--out ~/captures/rest1 --jsonl`.
4. In `rest1.manifest.json`: `attached` true and `attach_status` "capturing"; `sample_rate_hz` 199..201; `gaps.ring` 0; `clipped_samples_in_ring` 0; `read_overwritten_chunks` 0 and `slots_overwritten_during_export` 0; `timing.burst_dt_*` around 20 000 us with a small stamp error; `timing.resyncs` 0; `timing.copy_max_records` at most 8 and `timing.trigger_max_us` a few microseconds.
5. Frozen window: `slot0` has 400 records, the record at `slots[0].trigger_pos` (199) carries the `mark` flag, record times are 5 ms apart across the trigger, `flags` show up-valid and wheel-fresh at rest, the raw accel norm is about 16384 counts, `cmd_*` and `wheel_*` are 0.
6. Arm the robot briefly (separate from the smoke, owner's call): a read must fail with "robot is armed or in maintenance". Disarm and read again.
7. Roll back to the previous slot or keep it, as the owner decides.

### Physical session protocol (first real wall hits; not run yet)

Supervised, raised-wheel motion only with the owner's per-run go-ahead. **Do not mask the sonar or any other safety sensor in the first session**: the sonar, the stall rule and the stop paths stay as they are, the detector is passive. Per run: arm, drive straight at 0.1, 0.2, 0.3 m/s into (a) a padded and (b) a hard obstacle, frontal and oblique,
reverse once into a padded one; stop and disarm; `contact_capture_read.py --out run_NN`; `contact_label.py template` then `label` (or fill the CSV: onset from the plot, obstacle and speed in `note`), negatives from the same files (stops, reversals, turns, a pickup, driving over a cable). `contact_label.py score` gives
detected / missed / false events per minute against the host IMPACT rule. Wheel speed and command are in the capture. Calibrate the six numbers of the threshold table from these captures only.

## Build flag and tests

`OPENMBOT_CONTACT=1` in the environment (build script: `OPENMBOT_CONTACT=1 scripts/build_firmware.sh ...`) adds `contact_logic.c`, `contact_feed.c`, `contact_capture.c` and the definition; the default build is unchanged
(`tests/test_contact.py` configures the CMake file with and without the flag, `tests/test_contact_feed.py` checks that every other mention in the firmware sits inside an `#if OPENMBOT_CONTACT` region).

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

Done: the detector, the host harness and replay, the corpus, the pinned qualification, the firmware wiring, the telemetry message, the capture ring and its disarmed export, the offline labelling and scoring tools, the default-off build flag.
Not done, on purpose:

1. **Hardware evidence.** Nothing here ran on the robot: the sample clock against the real FIFO stamps, the ESP32 cost of the per-sample path (the capture info will report it), the PSRAM write cost, the 1 g rest reading, the pulse shapes. The stationary smoke above comes first, then the physical session.
2. **Accelerometer range.** At the chip's reset value (+/-2 g) a wall stop clips for two or three samples; `dv` is then a lower bound and the event carries the clipped flag. Writing `ACCEL_CONFIG` for +/-8 g is a separate, droppable commit on the branch `claude/imu-contact-accel8g` (`drivers/imu.c` one register write, `tests/test_imu_accel_range.py`, a note on the 4x coarser LSB against the chip noise); it is not part of the opt-in image until the owner asks for it.
3. **Real data**, then recalibration of the six numbers in the threshold table.
4. The pickup case wants the lift detection of the planned handling guard (`origin/feat/handling`) and the slip and lifted states of `origin/feat/stuck-detect` rather than the minimal tilt and vertical rules here.
5. **Open gaps**: events of the second 0.5 s refractory window are not reported; a hit while the attitude is invalid (gyro unhealthy) is not detected (the samples are still captured); the contact flags are not part of the 25 ms estimator history; direct (100 Hz) IMU mode is not fed; the command word is the lease setpoint, not the turn-controller output; the export needs the OTA TCP session, so it is reachable only over Wi-Fi.
