# Stuck, slipping and lifted detection

The wheels turn but the robot does not move: pushing against a wall or box, wheels spinning on a slippery patch, or the robot
lifted or on a stand. Other pieces cover the neighbours: the motion stall watchdog (`motion_stall.h`) handles commanded but
NOT turning wheels, the yaw-rate slip check (`estimation.c`, flag bit3) handles a turning body that disagrees with the wheel
differential, the host `LiftDetector` (`openmbot/telemetry.py`) is a host-side lift estimate. `stuck_logic.c` adds the
straight-line case and fuses everything into one state with a reaction.

## Where it runs

- `firmware/core/stuck_logic.[ch]`: pure float C, fixed state (`stuck_t`, about 1.3 kB), no allocation, no clock, no RTOS, only
  loops over three axes or a fixed ring. Host-compiled by `tests/test_stuck.py`.
- `firmware/core/stuck.[ch]`: glue. `estimation.c` calls `openmbot_stuck_pair()` once per encoder pair (about 50 Hz) after the
  IMU window; the glue reads the newest sonar sample, runs the detector, publishes the state and posts a STATUSTEXT event on
  a change. Built with OPENMBOT_ESTIMATION and OPENMBOT_IMU only.
- `motion.c` (10 ms control loop) asks `openmbot_stuck_reaction()` while a drive is published.

## Signals and evidence

| channel | evidence | confidence |
|---|---|---|
| vibration (VIB) | wheels roll straight above 0.08 m/s for 0.5 s and the IMU 5-25 Hz vibration (high-passed accel, RMS over 0.12 s, above the learned sensor floor) is below 9 mg; 1.0 s and below half of the driving reference learned while the robot was provably moving gives more | 0.45, 0.65 |
| linear (LIN) | over 0.3 windows the wheel speed changes by at least 0.08 m/s but the IMU forward velocity (accel integral, slow bias removed) follows by less than 25 % for 0.2 s | 0.5 |
| sonar (SONAR) | target nearer than 1.5 m, wheel travel over 10 cm with a steady heading, range change below 2 cm (strong); below 30 % of the travel (weak) | 0.85, 0.5 |
| rotational (ROT) | gyro below 25 % of the wheel yaw rate for 0.25 s (turn on the spot while blocked), or the existing slip flag for 0.2 s | 0.7, 0.35 |
| lifted: quiet | wheels spin for 0.4 s, IMU vibration below 4 mg (off above 6 mg) and exactly 1 g | 0.65 |
| lifted: tilt | gravity direction more than 20 degrees off the level reference (learned at rest, frozen while spinning), wheels spin | 0.7 |
| lifted: free fall | |a| below 0.5 g for 40 ms, held 1 s | 0.9 |

Vetoes: a sonar range that follows the wheel travel (0.4 s), a confirmed gyro turn, or an IMU velocity change that matches the
wheel change (0.8 s) all say "moving" and silence the stuck channels. An impact (deceleration over 0.12 g against the travel
direction that the wheels do not follow) restarts the vibration estimate and blanks it for 0.12 s, so the bump of a wall
contact does not read as driving vibration. A bump on a floor that the wheels follow is rejected the same way.

The stuck confidence is the noisy-or of the channels. The 5-30 Hz band is approximated by the pair-mean (a 20 ms boxcar, about
a 22 Hz low-pass) followed by a 4 Hz one-pole high-pass; the IMU FIFO rate (about 200 Hz) is not needed.

## States

`OK`, `SLIPPING` (confidence above 0.30 for 0.3 s, clears after 0.5 s), `STUCK` (confidence at least 0.60 for 0.4 s, or at
least 0.85 for 0.2 s; clears when the wheels stop for 0.5 s or the confidence is below 0.30 for 0.3 s), `LIFTED` (lifted
confidence at least 0.60 for 0.3 s, free fall at once; clears when the evidence is gone and the wheels have been still for
0.5 s). LIFTED wins over STUCK.

## Reaction

- The fused and gyro-only poses hold position (no wheel distance, yaw still from the gyro) while the state is STUCK or LIFTED.
  The wheel-only estimate is unchanged on purpose: it stays the raw wheel record.
- `motion.c`: STUCK for the grace period (default 1.0 s) disarms with `MOTION_STUCK` (12); LIFTED disarms at once with
  `MOTION_LIFTED` (13). Only while a drive is published and the detector is fresh (stepped within 200 ms). Configure with
  `native_core.stuck_policy(grace_ms, enabled)` (200..10000 ms; `enabled=False` reports only). Arming is never refused.
- Reporting: `health()['motion']` = `{stuck: ok|slipping|stuck|lifted, evidence (bits 1 VIB, 2 LIN, 4 SONAR, 8 ROT, 16 QUIET,
  32 TILT, 64 FALL, 128 moving veto), conf, lift_conf, transitions, grace_ms, reaction}`;
  `OPENMBOT_STATE.flags` bit5 stuck, bit6 lifted (`telemetry['stuck']` on the host); `stop_reason` 12/13; the M3 stop
  STATUSTEXT `M3 stop: stuck` / `lifted`; an event (`native_core.errors()` and STATUSTEXT) on every change: "stuck: wheels
  turning, robot not moving", "lifted: wheels turning, robot off the ground", "slipping: ...", "stuck: cleared".
- No motor current or load value exists (docs/POWER.md: no current sensor), so none is used.

## Simulation results

`python -m openmbot.sim_stuck` (`openmbot/sim_stuck.py`, wrapping `ArenaRobot`, 6 seeds): 50 Hz encoder pairs, 200 Hz IMU with
8/14.5/23 Hz vibration growing with speed, impact and bump transients, 31 Hz sonar. The vibration levels are an assumption, not
a measurement.

| scenario (0.15-0.35 m/s) | detected | latency from onset |
|---|---|---|
| wall or box push | 100 % STUCK | 0.76-0.79 s |
| low friction while driving / from standstill | 100 % STUCK | 0.77-1.36 s / 0.80-1.02 s |
| stand (wheels spin from rest) | 100 % LIFTED | 0.77-0.80 s |
| pick-up with tilt and hand tremor | 100 % LIFTED | 0.40-0.49 s |
| drop (free fall) | 100 % LIFTED | 0.03-0.05 s |
| turning in place on a stand | 100 % LIFTED | 0.77-0.78 s |

0.1 m/s is at the edge (pushes are caught after about 1.2 s, low friction from standstill in 4 of 6 runs). Normal driving
(straight 0.1-0.3 m/s, reverse, turn in place, square, start/stop pulses, arc, 8 floor bumps, approach and stop, 2 min of
reactive exploring among boxes): 0 alarms in 1412 s over 6 seeds. Step cost: about 60 ns on the host (about 2 us on the
ESP32 estimate), see `test_step_cost_benchmark`.

## Limits and hardware verification

- Thresholds for the IMU vibration (9 mg, 4 mg, floor 3 mg, 12 ms window) follow the simulator; the real chassis vibration
  and the CyberPi accelerometer noise are not measured. Verify on the robot (read `health()['motion']` while: driving 0.1,
  0.2, 0.3 m/s on carpet and hard floor; pushing a wall; driving onto a slippery sheet; holding the robot in the air; on a
  stand) and tune `STUCK_VIB_*` (compile-time `-D`).
- The linear and vibration channels need `accel_ok`; with the IMU lost, only sonar and rotational evidence remain.
- Sonar needs a target nearer than 1.5 m in the narrow forward cone; a soft target (cloth) may return no echo.
- Pushing a movable object (a box that slides) is correctly "not stuck" while it moves; a very light box is not detected.
- Wheel slip below the 0.3 s / 30 % confidence stays SLIPPING and never stops the robot.
- Slow speeds (below 0.1 m/s) and pure turns on the spot with a stalled body depend on the gyro channel only.
