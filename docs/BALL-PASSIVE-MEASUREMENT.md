# Passive Real-Ball Measurement Protocol (P0)

**No motor actuation is performed in this protocol.** Keep the chassis powered
off or the motion authority disarmed throughout every trial. These passive
experiments identify the inflatable ball's actual geometry, static compliance,
bounce resonance, damping, wheel-to-wheel coupling, and directional rib effects
before optimizing any controller.

## Equipment

- Stock mBot2 (502.123 g modeled mass; chassis power off or read-only disarmed IMU logging).
- Target inflatable gym ball at three repeatable inflation states: `soft`, `nominal`, `firm`.
- Tape measure / calipers and a visible metric scale reference (e.g. ruler or printed A4 grid) in the camera plane.
- Fixed tripod camera at **120–240 fps**, side view capturing the complete ball, floor contact patch, and robot chassis.
- Optional onboard passive IMU capture:
  - Existing direct-register `ring` `.npz` recorder (~85–90 Hz, same schema as `docs/evidence/2026-12-16/`), or
  - Higher-rate 200 Hz CSV/NPZ IMU capture (`time_s,ax,ay,az,gx,gy,gz`).

## Measurements

Repeat experiments 3–6 at **two rib orientations** (driven wheels aligned with
ribs vs. crossing ribs) and **three inflation states** (`soft`, `nominal`,
`firm`). Record at least 3–5 repetitions per condition.

| # | Experiment | Procedure | Quantity Identified |
|---|---|---|---|
| 1 | Unloaded diameters | Measure ball diameter along pole-to-pole, two orthogonal equatorial axes, and rib crest vs. trough; record mass and valve location. | Asphericity, rib height/count, mass |
| 2 | Static loaded diameter | Gently place stationary robot on top; measure vertical height drop $\Delta z_{\mathrm{load}}$ and equatorial bulge $\Delta D_{\mathrm{eq}}$. | Static global + local compliance |
| 3 | Vertical depress-and-release | Place stationary robot, gently depress vertically by **5–10 mm**, release cleanly while recording 120–240 fps video + passive IMU. | Heave natural frequency $f_n$, damping ratio $\zeta$, effective stiffness $k_{\mathrm{eff}}$ |
| 4 | Unilateral side depress | Gently depress one drive-wheel side by ~5–8 mm and release; record opposite wheel and caster motion. | Roll coupling & off-diagonal membrane stiffness |
| 5 | Caster-end depress | Gently depress the front caster end by ~5–8 mm and release. | Pitch coupling & caster/wheel load transfer |
| 6 | Unloaded ball settling | Roll unloaded ball gently on the test floor from several starting orientations; record stopping distance/time and final valve angle. | Rolling resistance & valve mass imbalance |
| 7 | Motors-off release baseline | Place stationary robot at small controlled tilt/offset and release gently without actuation (catch safely before floor impact). | Passive instability & fallout time/direction (sim validation target) |

## Analysis Workflow

Run the host-side system identification tool against a recorded ring-down trace:

```bash
python3 -m sim.mujoco.ball_sysid \
  --imu path/to/ringdown.npz \
  --profile nominal \
  --diameter-mm 600 \
  --ball-mass-kg 1.45 \
  --static-indent-m 0.006 \
  --out /tmp/ball-sysid-report.json
```

For video marker CSVs (`time_s,z_m` or `time_s,y_px` with `--px-per-m`):

```bash
python3 -m sim.mujoco.ball_sysid \
  --video-csv path/to/side_track.csv \
  --px-per-m 1850.0 \
  --out /tmp/ball-sysid-video.json
```

Every emitted parameter carries an explicit provenance tag (`measured`,
`fitted`, or `assumed`) so unmeasured ranges remain clearly marked until
replaced by bench captures.

## Gate Before Controller Optimization

Before promoting a new learned or MAP-Elites controller, compare simulated
motors-off release traces (`sim.mujoco.ball_elastic` + `sim.mujoco.ball_release`)
against the recorded passive trials (experiments 3 and 7) using
`sim.mujoco.ball_sysid.compare_passive_traces`.
