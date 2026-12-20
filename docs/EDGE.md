# Edge / cliff protection

The robot stops before a table edge or a stair and refuses to drive further forward until it has backed off.
The logic is `firmware/core/edge_logic.c` (pure float32, host-compiled in `tests/test_edge.py`), the glue is
`firmware/core/edge.c` (called from the 100 Hz motion control task), the scenarios are `openmbot/sim_edge.py`.
Hardware status: **unverified**. The thresholds come from the simulator and from the robot model
(`docs/ROBOT-MODEL.md`); the meaning of the colour bytes still has to be confirmed on the robot (see "Hardware
checks").

## Signals

| Evidence | Source | Rule (normal sensitivity) | Reaction |
|---|---|---|---|
| `pre` (drop ahead) | quad colour sensor, 4 spots at x +0.082 m, 11-19 mm above the floor | a spot with a floor baseline of at least 16 counts reads at most 3 counts and below 1/8 of its baseline for 30 ms | stop, latch "no forward" |
| `at` (nose dip) | fused 6D pose (`attitude_logic.c`), pitch and pitch rate at 50-200 Hz | pitch at least 6 deg below its slow (2 s) baseline, reached at 50 deg/s or faster within the last 0.3 s, held 70 ms | stop, latch |
| `fall` (free fall) | accelerometer magnitude of the estimator pair | below 0.4 g for 60 ms while moving | stop, latch |

* The colour sensor reads a reflectance-like level (7-bit BYTE, assumed: floor high, no surface near zero).
  The floor baseline per spot is a running mean (time constant 1 s, 4 s on darker patches) that is only fed by
  readings with a surface, so carpet, tiles and a changing floor adapt and a drop never pulls the baseline down.
  A spot with a baseline below 16 counts is not evidence (guard unarmed for that spot, `health` shows
  `armed: False` when none is armed).
* Dark tape and darker floors still reflect: a line crossing is not "no surface". Tape that reflects less than
  about 10 % of the floor (about 7 of 70 counts) looks like no surface to a noisy sensor and can stop the robot.
  Use tape with some reflectance or lower the sensitivity.
* The pose evidence is the secondary path (a ramp changes the pitch slowly and the baseline follows it, a bump
  comes back to the baseline within tens of milliseconds, a dropping caster dips fast and stays). It is also
  late: the colour sensor sees the edge 19 mm before the caster and 82 mm before the axle.
* Pose and free-fall evidence only count while the robot is moving (driving or wheel speed above 2 cm/s).
* The edge evidence is never taken from stale data: when the colour sample is older than the driver's
  freshness (2 s in on-change mode) or the mBuild chain is unpowered, the spots give no evidence.

## Reaction

* `MOTION_EDGE` = 14 is the stop code. It stops a drive that has a forward component (`pre`, `at`) and any
  drive on `fall`. The stop count is in `health()['stop_counts'][14]`; `native_core.status()['stop_reason']`
  and `OPENMBOT_STATE.stop_reason` carry 14.
* The "no forward" latch: `openmbot_motion_drive` clamps a forward linear speed to 0. A drive with turning
  stays allowed (turning in place keeps the sensor inside its 82 mm circle), a pure forward drive is refused
  like any refused drive (returns False / a MAVLink refusal). Reverse always passes.
* The latch clears after 5 cm of reverse travel (wheel speed) if no spot is lost any more, after 2 s standing
  still with the floor visible under all spots (colour latch only; a nose-dip or free-fall latch needs the
  back-off), or with `native_core.edge_override(ms)`.
* STATUSTEXT (event ring, warning): `edge: stopped at a drop ahead`, or `edge: drop ahead, forward blocked`
  when nothing was driving, or `edge: free fall, stopped`.
* `OPENMBOT_STATE.flags` bit 7 (value 128) is set while the latch is active. Bits 5 and 6 are reserved for
  `feat/stuck-detect` (stuck, lifted).

## Configuration

* `native_core.edge_policy([enabled[, sensitivity]])` returns `{'enabled', 'sensitivity'}`; sensitivity 0 low,
  1 normal (default), 2 high. Default: enabled, normal.
* `native_core.edge_override([ms])` ignores the colour evidence and clears the colour latch for `ms` (default
  2000, at most 5000, 0 cancels). Nose dip and free fall keep stopping.
* `native_core.health()['motion']['edge']` has `enabled, sensitivity, armed, blocked, color_ok, override, pre,
  at, fall, last (0 none, 1 pre, 2 at, 3 fall), last_age_ms, baseline (per spot)`.
* A faster colour read is one call and not needed for the default: `native_core.report_mode('quad_color', 2, 25)`
  (periodic push every 25 ms, hardware unverified) cuts the detection latency by up to 75 ms.
* The MAVLink peripheral/parameter path is not wired (the policy is a native call only).

| Sensitivity | "no surface" level | confirm | pitch dip / rate / hold | free fall | extra |
|---|---|---|---|---|---|
| 0 low | at most 2 | 60 ms | 8 deg / 70 deg/s / 100 ms | 0.3 g, 80 ms | |
| 1 normal | at most 3 | 30 ms | 6 deg / 50 deg/s / 70 ms | 0.4 g, 60 ms | |
| 2 high | at most 5 | 15 ms | 4.5 deg / 35 deg/s / 50 ms | 0.5 g, 40 ms | a patch below 30 % of the floor also counts after 5 cm of forward travel |

## Latency budget and stopping margin

Chain: the module samples the floor (period 100 ms on change, 0-100 ms until the frame is pushed), the frame
reaches the core (a few ms), the confirm time (30 ms) and the next control tick (10 ms) follow; the stop is
published to the UART2 owner within one tick, and the shield needs 0.2-0.3 s (measured) until the wheels slow,
then about 50 ms to stop. The robot travels `v * (detection + lag)` after the sensor crosses the edge.
Geometry: the sensor is 8.2 cm ahead of the axle and 1.9 cm ahead of the caster. The robot tips when the
axle passes the edge, so the **axle margin** is the number that matters.

Worst case over 5 sampling phases and 3 noise seeds, `python3 tests/test_edge.py`, positive = the axle stopped
before the edge, "falls" = the axle passed it:

| speed m/s | shield lag 0.20 s | 0.25 s | 0.30 s | 0.25 s with 25 ms colour period | detection delay at 0.25 s |
|---|---|---|---|---|---|
| 0.10 | +4.7 cm | +4.2 cm | +3.7 cm | +5.0 cm | 50-130 ms |
| 0.15 | +3.0 cm | +2.3 cm | +1.5 cm | +3.3 cm | 55-125 ms |
| 0.20 | +1.4 cm | +0.4 cm | falls (-0.6 cm) | +1.8 cm | 40-120 ms |
| 0.25 | falls | falls | falls | falls | 35-105 ms |
| 0.30 | falls | falls | falls | falls | 50-130 ms |
| 0.40 | falls | falls | falls | falls | 30-130 ms |

(The detection delay is from the sensor crossing the edge to the guard event; 100 ms of it is the colour
module's sampling period and disappears with the faster report mode.) Edges at 30 degrees to the path stop
with the same margins (one spot sees the edge first).

**Recommendation for table use: at most 0.15 m/s forward.** That keeps at least 1.5 cm of axle margin
for a 0.3 s shield lag (3-4.7 cm at 0.10 m/s). 0.20 m/s only works with the
fast colour report and a shield lag of 0.25 s or less. Above 0.25 m/s the colour sensor cannot protect: the
8.2 cm lead is used up by the shield lag alone (0.25 s x 0.25 m/s = 6.3 cm) before any detection delay. The
cap is a recommendation (and the table-mode app's job); the guard does not limit the speed itself. Pure
nose-dip stops (no colour evidence) come after the caster has dropped: they limit the damage, not the fall.

## False-stop checks (simulator, normal sensitivity)

0.10-0.40 m/s, 5 sampling phases x 2 seeds, no stop and no latch for: 20 mm and 50 mm black tape (12 % of the
floor level), a 30 mm tape at 12 %, a floor change to 55 % and to 25 % of the floor level, a 5 deg ramp down
and up (also 8 and 10 deg down), a 5 mm and a 6 mm threshold bump. A bump of 8-10 mm false-stops on the nose
dip at some speeds (the wheels climbing it dip the nose by `atan(h / 63 mm)`); at high sensitivity a 5 mm bump
and a wide dark tape also stop, and a darker floor (25 %) stops after 5 cm.

## Limits

* The colour bytes are assumed to be a reflectance-like level (not mapped in the driver registry). If they are
  colour classes the guard stays disarmed (baseline below 16) or must be re-tuned.
* No protection from behind, from the sides, in reverse, or while the colour sensor is unpowered or stale;
  a drop under only the wheels is not seen by the colour sensor.
* The speed limit above is physical: faster driving needs a faster shield stop, not more logic.
* The guard does not stop the robot while it is only turning: a turn pivots on the axle and the sensor stays
  within 82 mm of it.

## Hardware checks (before relying on it)

1. Read `native_core.color_sensor()` over floor, tape, carpet and with the robot held over a gap: confirm that
   no surface reads near 0 and the floor reads well above 16; note the dark-tape level.
2. Robot at 0.10 m/s towards a table edge with a hand ready to catch it: expect `edge: stopped at a drop ahead`,
   stop code 14, the axle on the table; then try forward (refused) and reverse (allowed, latch clears after
   5 cm).
3. Repeat at 0.15 m/s; measure the stopping distance (the model predicts 3 cm axle margin).
4. Drive over black tape, a carpet edge and a door threshold at 0.15 m/s: no stop.
5. Hold the robot in the air and release it over a soft surface (free-fall stop).

The stopping margin numbers come from the simulator; replace them with measured ones.
