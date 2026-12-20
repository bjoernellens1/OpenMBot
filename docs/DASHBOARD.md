# Browser dashboard (no ROS)

`scripts/dashboard.py` is a standalone adapter that streams the mBot2 into any
Foxglove-compatible viewer — **Lichtblick** (the open fork of Foxglove Studio,
web or desktop) or **Foxglove** — over a plain Foxglove WebSocket. No ROS
installation is required: it uses only the Python `openmbot` package, the ROS
package's pure `twin_core` odometry, and the `foxglove-sdk` pip package.

**The dashboard is read-only.** The real-robot session always connects with
`allow_motion=False`; the adapter only reads encoder and range sensors and never
arms or drives the robot.

## Requirements

```bash
python3 -m pip install foxglove-sdk   # provides foxglove + foxglove.messages
```

(`pymavlink` is not needed by this adapter.)

## Running

Simulated robot (drives a slow circle so the 3D view moves):

```bash
python scripts/dashboard.py --sim
```

Real robot over MAVLink 2 (default, read-only; `--key` defaults to
`~/.config/openmbot/link.key`, the 32-byte Link key file the signing key is derived from). Use
`--protocol link` for the Link TCP fallback, which has no IMU, estimate or status topics:

```bash
python scripts/dashboard.py --host 10.42.0.230 --key ~/.config/openmbot/link.key
python scripts/dashboard.py --host 10.42.0.230 --protocol link
```

Options:

| Option | Default | Meaning |
| --- | --- | --- |
| `--sim` / `--host HOST` | — | simulated vs. real robot (mutually exclusive, one required) |
| `--protocol {mavlink,link}` | `mavlink` | protocol for `--host` |
| `--key PATH` | `~/.config/openmbot/link.key` | Link key file for `--host` |
| `--port PORT` | `8765` | Foxglove WebSocket port |
| `--record OUT.mcap` | — | also write the stream to an MCAP file (via `foxglove.open_mcap`) alongside the live server |
| `--rate HZ` | `20` | sample and publish rate |

Stop with Ctrl-C; shutdown is clean (server, MCAP file and robot session are closed).

## Opening it

- **Lichtblick (web):** open the Lichtblick URL you serve, choose
  *Open connection* → *Foxglove WebSocket* → `ws://localhost:8765`.
- **Lichtblick (desktop) / Foxglove (desktop):** *Open
  connection...* → *Foxglove WebSocket* → `ws://localhost:8765`.

Then add a **3D panel** (shows the robot model driven by `/tf` plus the `/path`
trail) and **JSON** or raw-text panels for `/wheels` and `/range`.

## Topics

| Topic | Schema | Contents |
| --- | --- | --- |
| `/tf` | `FrameTransforms` | `odom → base_footprint` from `DiffDriveOdometry` (imported from `ros/openmbot_ros/openmbot_ros/twin_core.py`, wheel radius 0.0325 m, half track 0.056 m), `base_footprint → base_link` (one wheel radius up), `base_link → {left_wheel, right_wheel}` rotating about +Y with the encoder angles, and `sonar_link`, `caster_link`, `imu_link` fixed to `base_link` |
| `/odom` | `PoseInFrame` (frame `odom`) | current pose |
| `/path` | `PosesInFrame` (frame `odom`) | trail of the last 500 poses |
| `/wheels` | JSON | `{"left_rad", "right_rad", "left_rpm", "right_rpm"}`; RPM from encoder deltas between samples |
| `/range` | JSON | `{"range_m"}`, `null` when the sonar saw no echo |
| `/scene` | `SceneUpdate` | a beam line and a small cone marker in `sonar_link`, published while an echo is present |
| `/imu/attitude` | JSON | MAVLink only: `{"roll_deg", "pitch_deg", "yaw_deg", "roll_rad", "pitch_rad", "yaw_rad", "yaw_gyro_rad"}` from `ATTITUDE`, yaw counter-clockwise like the pose; not published while the stream is stale |
| `/estimate` | JSON | MAVLink only: the robot's own pose estimate (`ODOMETRY`) `{"x_m", "y_m", "yaw_rad", "yaw_deg", "source"}` |
| `/status` | JSON | MAVLink only: `{"battery_v", "stop_reason", "stop_code", "colors_raw", "armed", "owner"}`; `stop_reason` is the motion stop reason of `OPENMBOT_STATE` (`idle`, `requested`, `expired`, `encoder_stale`, ...), `colors_raw` the four raw quad-colour bytes (unmapped) |
| `/robot_description` | JSON | `{"urdf": "<the mBot2 URDF text>"}` |

### URDF expansion

`mbot2.urdf.xacro` needs the `xacro` tool to expand in ROS. So the dashboard
ships a tiny built-in expander (`dashboard.expand_xacro`) that handles exactly
the constructs used by that file — `<xacro:property>` definitions,
`<xacro:macro>` definitions and calls, and `${...}` arithmetic evaluated in a
restricted namespace (the properties plus a few `math` helpers like `pi`). It
runs at startup on `ros/openmbot_ros/urdf/mbot2.urdf.xacro` and publishes the
resulting plain URDF text, so no `xacro` install is required.

## Tests

```bash
python3 -m pytest -q -p no:cacheprovider tests/test_dashboard.py
```

The pure helpers (odometry → transforms, wheel RPM, path ring buffer, URDF
expansion) and the dashboard loop run without hardware or the Foxglove SDK.
The end-to-end `--sim` run that records a non-empty MCAP file is skipped
automatically when `foxglove-sdk` is not installed.
## Saved layouts

Three Lichtblick/Foxglove layouts live in `docs/lichtblick/`. In Lichtblick open **Layouts -> Import from file** and pick the file:

- `openmbot-drive.json` - chase-camera 3D view following `base_link` (robot model, driven path, sonar beam), speed / sonar range / battery gauges, link / motion / battery / stop-reason indicators (the stop reason needs MAVLink) and a speed-and-turn-rate plot.
- `openmbot-diagnostics.json` - top-down 3D view, `/diagnostics` key/values, link-state timeline and plots for wheel rpm, body velocity, sonar range, battery, odometry position and yaw, and wheel encoders. The yaw plot shows odometry yaw next to the MAVLink IMU yaw (`/imu/attitude.yaw_deg`, empty with `--protocol link`), and a second timeline shows the stop reason (`/status.stop_reason`).
- `openmbot-overview.json` - large 3D view with the three key gauges.

![Drive layout](img/lichtblick-drive.png)
![Diagnostics layout](img/lichtblick-diagnostics.png)
![Overview layout](img/lichtblick-overview.png)
![Robot close-up](img/lichtblick-robot-closeup.png)

## Robot model

The 3D view shows a procedural, original mBot2 model (blue anodised chassis, CyberPi-style controller with square 128x128 screen, LED domes and joystick, ultrasonic module with eye LEDs, colour-sensor board, motors, tyres with tread, ball caster). It is generated from one spec; see [ROBOT-MODEL.md](ROBOT-MODEL.md) for the formats, frames and how to regenerate (`python3 scripts/gen_robot_model.py`).

Lichtblick's URDF layer ignores the colours inside GLB meshes (every URDF mesh gets one flat colour), so the dashboard publishes the GLB files embedded in a `foxglove.SceneUpdate` (`ModelPrimitive`) on `/robot_model` every 5 s, attached to `base_link`, `left_wheel` and `right_wheel`; the wheels spin with `/tf`. The layouts therefore need no URL and no URDF layer. `ros/openmbot_ros/urdf/mbot2.urdf.xacro` references the Collada meshes for RViz; the `/robot_description` topic carries the primitive-only `mbot2_simple.urdf` because a viewer cannot resolve `package://`.

The dashboard also serves `http://localhost:8766/mbot2.urdf` (mesh URIs rewritten to the server's own `/meshes/` URL), `/meshes/*.glb|dae` and `/frames.json` (every frame in `base_link`, screen, LED and eye metadata) (CORS enabled; `--model-port 0` turns it off) for tools that want a URDF layer or the raw meshes. `--sim` drains a simulated battery (about 90 % downward) on `/diagnostics.battery_percent`, where the real robot reports it.

`/speed` also carries `yaw_deg`, `x_m`, `y_m` (odometry pose). Chrome 142+ asks permission for a https page to reach `ws://localhost`; allow it (headless: `--disable-features=LocalNetworkAccessChecks`). The dashboard speaks only `foxglove.sdk.v1`, which current Lichtblick offers.

`/robot_description` is re-sent every 2 s as `{"data": <urdf>}` (std_msgs/String shape), so a viewer that connects late still loads the model.

## Timestamps

For a Link source whose firmware advertises device timestamps, message timestamps (`/tf`, `/odom`, `/path`) are the
sample's device acquisition time mapped to the host wall clock (receipt time minus the sample's age); other sources
use the receipt time. Details: [TIMING.md](TIMING.md).
