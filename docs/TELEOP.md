# Teleoperation

OpenMBot can be driven three ways: the terminal app (`scripts/teleop.py`), the browser app
(`scripts/teleop_web.py`), or autonomously via the arena scripts. This page covers the two
"human drives" modes, with focus on the browser app (keyboard, gamepad, phone).

Safety model (both apps): **hold to drive, release to stop.** The browser resends the current
command every 50 ms; if that stops (tab hidden, page closed, network gap) the robot stops within
300 ms. The robot's own lease stops it if the server dies. Blur / `visibilitychange` and Space
keyboard / B gamepad all clear the command immediately.

## Keyboard (terminal, `scripts/teleop.py`)

`ros2 teleop_twist_keyboard` layout plus arrows; hold several keys to blend forward and turn:

```
u i o        forward-right, forward, forward-left
j   l        turn left, turn right
m , .        back-left, back, back-right
```

| Key | Action |
| --- | --- |
| arrows, `u i o j k l m , .` | hold a direction to drive |
| `k` or Space | stop |
| `q` / `z` | faster / slower (both, 10 %) |
| `w` / `x` | linear faster / slower |
| `e` / `c` | angular faster / slower |
| `1`-`9`, `0` | speed limit 1-10 |
| `Esc` / Ctrl-C | quit (terminal only) |

Start it with `python scripts/teleop.py` (Wi-Fi, MAVLink 2 by default), `--protocol link` (the Link TCP fallback) or `--usb /dev/ttyUSB0` (always the Link). The signing key is derived from the same `~/.config/openmbot/link.key`.

## Browser app (`scripts/teleop_web.py`)

One responsive page: status pill (DRIVING / STOPPED / REFUSED / NO LINK / MAINTENANCE), link dot with RTT, battery, a large joystick (mouse or touch), an always-visible STOP button, commanded-vs-measured velocity bars (measured from the encoder deltas in the `/cmd` reply), a 10 s speed chart, slow/normal/fast presets and the Debug table. `--fake` shows the link as `sim/fake`. On phones the settings sit in a drawer; landscape works.

![Browser simulator on desktop](img/teleop-desktop.png)
![Browser simulator in the phone layout](img/teleop-phone.png)
![Browser simulator in landscape](img/teleop-landscape.png)

```
python scripts/teleop_web.py            # http://127.0.0.1:8080
python scripts/teleop_web.py --fake     # UI only, no robot
python scripts/teleop_web.py --host 10.42.0.230 [--protocol mavlink|link]   # real robot; MAVLink 2 (UDP) is the default, Link TCP the fallback
python scripts/teleop_web.py --listen 0.0.0.0:8080   # phones on the same Wi-Fi/hotspot
```

The page has a 3x3 on-screen pad (mouse or touch), the two limit sliders (max speed m/s, turn
rate rad/s), and a big status banner. Commands are sent as analog floats in `[-1, 1]`:
`linear = forward * max speed`, `angular = turn * turn rate`.

### Gamepad (browser Gamepad API)

Press a button on the gamepad first so the browser reports it. The page polls
`navigator.getGamepads()` every 50 ms, applies a 0.12 deadzone (with rescaling), and gamepad
input wins over keys while a stick is outside the deadzone. "Gamepad: \<id\>" appears in the
status area when connected.

| Input | Action |
| --- | --- |
| Left stick Y | forward / back (up = forward) |
| Right stick X (or left stick X if the pad has only 2 axes) | turn (left = positive) |
| RT / R2 | boost: max speed = the slider value (otherwise 60 % of the slider) |
| A / cross | nothing |
| B / circle | stop |

### Phone (touch joystick)

1. Put the phone and the robot's Wi-Fi on the same network (or the robot's hotspot).
2. Start the server on the laptop/Pi with `--listen 0.0.0.0:8080`. A non-loopback listen
   requires an access token: one is generated (8 random chars) unless you pass `--token XYZ`.
   The startup line prints the full URL, e.g. `http://192.168.4.23:8080/?token=Ab12Cd34`.
3. Open that exact URL (token included) on the phone. The page then sends the token with every
   command; a `/cmd` without the right token (header `X-Teleop-Token` or JSON field `token`) is
   rejected with 403. Loopback (`127.0.0.1`) needs no token.
4. The touch/mouse joystick is the main control (the old 3x3 pad is gone; keys still work): drag the knob to drive (up = forward, right = turn right), release and the knob
   springs back to zero. Page scrolling during the drag is suppressed.

Firewall: the teleop web server is **TCP**, not UDP, so open the TCP port:

```
sudo firewall-cmd --zone=nm-shared --add-port=8080/tcp
```

(`--add-port=8080/udp` is NOT it — UDP would never match this server.) Loopback-only usage needs
no firewall change.

### Safety notes

- 300 ms deadman: the page resends every 50 ms; any gap stops the robot within 0.3 s.
- Releasing all input, Space, B, window blur, or a hidden tab stops the robot.
- The speed/turn sliders cap the limits; the host and firmware clamp on top of those.
- Anyone with the URL and token can drive the robot — treat a non-loopback `--listen` as
  "trusted LAN/hotspot only", and keep the default `--listen 127.0.0.1:8080` otherwise.

### 3D view, simulator, install and headset (`scripts/teleop_web.py`)

The page has a full-screen 3D background (three.js r180, vendored under `scripts/web_static/three/`, no CDN, no build step, works offline on a LAN) with the controls as translucent glass cards on top. Chase / top / orbit camera (button in the top bar; drag the background to orbit, the joystick never moves the camera); the chase camera frames the robot at about a quarter of the free view height with the path and walls ahead visible. Everything lives in one ROS-frame root (REP-103, x forward, y left, z up); the single z-up to y-up conversion is the rotation of that root. The frame tree (`GET /frames.json`) comes from the one robot spec (`openmbot/model/mbot2_spec.py`, the same source as the URDF, meshes and `ros/openmbot_ros/frames.json`), so the page has no frame table of its own.

![Desktop](img/teleop-desktop.png)
![Phone](img/teleop-phone.png)
![Phone landscape](img/teleop-landscape.png)
![Tablet](img/teleop-tablet.png)
![Ultrawide](img/teleop-ultrawide.png)

What it shows, all placed at spec frames:

- **Robot**: the GLB meshes from `ros/openmbot_ros/meshes/` (procedural mBot2 when absent). The five CyberPi LEDs sit at `cyberpi_led_0..4`, the display texture at `cyberpi_screen` (physical size and orientation from the spec), the eight eye segments at `sonar_eye_0..7` (dark unless a backend provides them: nothing is invented). The robot's own LED and display code (`firmware/core/status_display.py`: `led_frame`, `render`) is evaluated on the host from live state; this mirrors the robot logic, it is not a framebuffer readback.
- **Sonar**: the beam starts at `sonar_link`, which is exactly the midpoint of the two transducer frames (`sonar_left`, `sonar_right`). Fresnel-rim volumetric look with falloff along the beam, one scan band per sample, a soft fade at the hit, a hit core and halo, a floor decal and the range label; no echo shows a dashed cone. World-fixed echo hits fade over 3 s.
- **Colour sensor**: a thin light shaft from each `quad_spot_*` frame to the floor in the measured colour, a soft-edged disc and a faint colour bleed; painted colours leave fading stamps.
- **Map**: sparse-map cells become frosted-glass wall blocks that rise (and sink when a cell empties) in about 200 ms with confidence as height, an emissive top edge in the distance colour ramp (warm near, cool far), a brief flash on the cell a sonar echo just hit, and a faint floor tint over the known free space. Map: Voxels / TSDF heat map / Off in the Backend card. "Arena: Ghost" outlines the true simulator obstacles for comparison with the map.
- **Also**: predicted-path ribbon from the commanded (v, w), trail, an optional compass ring with odometry and IMU yaw (off by default; the **Compass: Off/On** button in the backend panel toggles it and the choice is remembered in the browser), readout of attitude and range.

**Look.** ACES tone mapping with sRGB output and a PMREM environment (`RoomEnvironment`, built once). Desktop adds selective bloom (UnrealBloom on HDR emissives only: LEDs, wall edges, hit cores; loaded on demand, so phones never download it). On desktop and tablet the floor mirrors the dynamic layers (robot, lights, beams, walls) through a half-resolution, at most 30 Hz planar reflection, fresnel weighted, blurred and faded with distance, so LEDs and beams leave glowing streaks; phones use a third of the resolution at 15 Hz with the robot and lights only; in XR only environment reflections remain. Halo sprites are the glow on phone and XR. Adaptive quality drops the planar reflection first, then bloom, then shadows, then the pixel ratio, and restores them slowly with back-off. When nothing moves the page renders on demand (about 1 Hz, more for LED changes).

**Real backend protocol.** `--protocol mavlink` (default) carries commands, the deadman lease and telemetry over one MAVLink UDP endpoint: the telemetry reader is fed from the MAVLink session's own receiver, so there is no second socket. `--protocol link` uses the Link TCP session plus a separate telemetry reader. Speech (`say`) exists only on the Link; the page has no speech input.

**Robot | Simulator.** The Backend toggle (top bar on wide screens, drawer on phones, SIM badge, cyan accent and a faint SIMULATION watermark in sim) switches the active backend at runtime. Switching stops the old backend first, drops the deadman/lease state and ignores the stick for 0.6 s; switching to Robot asks for a confirm. Real is connected lazily and a failed connect shows NO LINK, never a silent fallback to the simulator. `--mode sim|real` sets the start mode (default: real if `--host` is given or the Link key file exists, else sim); `--fake` / `--sim` are aliases for `--mode sim`. The simulator is `openmbot/sim.py` plus `openmbot/sim_arena.py` (box obstacles with a ray-cast sonar, battery drain, IMU yaw with drift, a painted floor track for the colour sensor); "Reset sim" restarts it.

**Robot IP address.** In the Backend card, enter the robot's new IPv4 address and select **Connect**. The dashboard stops the current session, switches to Robot mode, and connects to the new address. Release the controls after switching before driving again. The address applies to all tabs using that dashboard until the server restarts, when `--host` supplies the startup address again.

**Telemetry.** `GET /telemetry` is a Server-Sent-Events stream (same keys for both backends, see `openmbot/telemetry.py`), `GET /state` the compatible JSON state, `GET /map` a full map snapshot, `GET /frames.json` the frame tree from the expanded URDF (`/screen.png` the mirrored display). Real fields on the Link today: encoders (device-stamped), range, battery percent, RTT. Null on the real robot: roll/pitch/IMU yaw (MAVLink only, not on the Link), quad colour, battery voltage, device pose estimate (the pose is host-side wheel odometry, `pose_source: wheel-odometry`; the simulator reports ground truth). The client interpolates timestamped poses with a 50 ms simulator buffer and a 150 ms robot buffer to smooth Wi-Fi bursts. Joystick commands and current range bypass that buffer. The quad colour sensor spots are the spec's `quad_spot_*` frames.

**Install on your phone.** Installing and the service worker need HTTPS (or localhost), so run `python scripts/teleop_web.py --https --listen 0.0.0.0:8443`. A self-signed certificate (SAN: hostname and the host's LAN addresses) is created once in `~/.config/openmbot/teleop-tls/` (never committed) and the phone URL is printed. Android Chrome: open the URL, accept the certificate warning once (Advanced, Proceed), then menu, Install app (or the Install button in the drawer). iPhone Safari: open the URL, accept the certificate (a profile install is needed for a fully trusted cert), Share, Add to Home Screen. The shell (page, scripts, three.js, icons, GLBs) is cached by `/sw.js`; `/cmd`, `/state`, `/telemetry`, `/map`, `/mode`, `/sim` are never intercepted, so offline or without the robot you see the shell with NO LINK. In the installed app the screen stays awake while driving. Plain http still works (no service worker).

**Drive from a Meta Quest.** Run with `--https`, open `https://<pc-ip>:<port>/?token=...` in Quest Browser, accept the certificate, then Enter VR or Enter MR (shown only when supported). The robot, path, beam and trail sit on a virtual table 0.8 m ahead (default 3x scale; left stick scales it and sets its height). Hold the right grip and push the right stick to drive (deadman: release stops at once), A or X is STOP, the trigger is full speed. Session end, a hidden session, a removed controller or lost tracking send an immediate stop. A world-locked HUD shows state, link, battery and speeds. The XR path feeds the same `/cmd` loop as the joystick; the deadman and lease protocol is unchanged. The XR path is exercised headless with the IWER Quest 3 emulator and node tests of the input mapping; not yet on a headset.

**Budgets.** Desktop 60 fps, mid-range phone 45 fps or better, Quest 72 fps; page JS at most 1700 lines excluding three.js (guarded by a test); first load at most 1.5 MB excluding the GLBs (guarded by a test; three.js is about 0.7 MB min, bloom is fetched only on desktop); telemetry about 20 samples/s of roughly 1 KB. Perf overlay: `?perf=1` or key P (fps, frame ms, JS ms, draw calls, triangles, quality level); the Debug table has the same numbers. Hot-path functions are statically guarded against allocation and GPU readback. Measured in headless Chrome (AMD iGPU, vsync-limited to 60 Hz) driving the sim arena with the map built: desktop 1600x1000 60.8 fps, JS 1.4 ms/frame; desktop with 4x CPU throttle 60.7 fps, JS 3.2 ms; phone 390x844 (DPR 3) 60.6 fps, JS 1.4 ms; phone with 4x throttle 60.8 fps, JS 2.6 ms; quality level 0 throughout. Tests: `tests/test_teleop_web_3d.py` (assets, PWA, TLS, modes, map, mirror, budgets, guards), `tests/test_teleop_mavlink.py` (real backend over MAVLink), `tests/js/lib.test.mjs` (interpolation, frame tree, map decode, XR mapping) and `tests/test_teleop_xr.py` (Quest 3 in the IWER emulator, test-only copy in `tests/web/iwer`, never served: grip plus stick drives, grip release zeroes, session end stops).

## Real-robot behaviour and the debug log

- **Pose.** The 3D view uses the robot's fused 6D MAVLink ODOMETRY when available, including height, roll and pitch from the same encoder-pair snapshot as position and yaw. The robot sends it in a dedicated datagram as soon as the estimator publishes a fresh pair. The map and SLAM preview interpolate the pose to the sonar timestamp and use it to project slant ranges into the map plane. They skip likely floor returns based on the beam axis, with a small pitch allowance and the floor at the odometry origin. Firmware with planar odometry retains the legacy attitude display and planar mapping. If the device estimate stalls, disappears or jumps, the display falls back to the continuous host track (`pose_source: host-odometry+imu`, or `wheel-odometry` without a valid gyro). Wheel-slip or stand detection can hold the track and pause mapping.
- **Calibration.** Pass `--calibration path.json` with measured fields from `openmbot.mapping.Calibration`; for example wheel radius and track in metres, per-wheel scale, gyro gain and residual bias, or sonar scale and offset. The nominal settings are used unless a calibration file is supplied. A custom calibration takes precedence over legacy planar device odometry when wheels are available. The fused 6D device estimate retains priority. Measure wheel travel on the floor, angle against a known turn, and sonar against several measured target distances before fitting values. The firmware already removes its measured gyro bias, so only a measured residual belongs in this file.
- **SLAM preview.** Add `--slam-preview` to process real sonar in a host-side filter and compare its pose with the display pose in **Debug**. The preview uses device timestamps and can gather scans as you drive and turn. See [SLAM](SLAM.md) for timing measurements and current limits.
- **Local sensors and global map.** The active beam, echo range and optional **Park sound** show the latest sonar reading. The tone speeds up inside 0.40 m and stops on a stale or missing echo. Turning in place can add short, tentative voxels in new directions. Taller pillars require three independent viewpoints, including changes in distance or bearing from different chassis positions. Missed returns give no new real-map evidence.
- **Onboard SLAM preview.** This card appears when Robot mode receives `OPENMBOT_SLAM_STATE` from a test firmware build. Use **Enable**, then **Record sweep**, turn the robot through a full circle with the normal drive controls, and choose **End sweep**. The device can end a sweep at its sample limit. Use the onboard sonar acquisition rate to plan the turn. Amber lines show complete wall sets aligned to the fused odometry at the reported device timestamp. The live robot pose and sonar voxel map still use fused odometry. Only the controlling dashboard can change SLAM settings. The card reports when the robot has applied each change.
- **Floor sensor.** The Debug panel shows the four spot readings, estimated RGB when a palette is configured, and the derived lightness.
- **On stand.** The host checks wheel-implied turns and acceleration against the IMU. It also checks straight travel against repeated close sonar returns and a steady IMU after removing pitch-induced gravity from the forward acceleration. When these checks indicate slip, the displayed pose holds, new map and trail evidence pause and the page shows ON STAND. The wheel readings still show the measured spin. Agreement with the body sensors resumes tracking from the held pose. Steady straight travel without a useful sonar echo is ambiguous.
- **Control.** The control loop reads cached telemetry while clock sync runs in the background. After a delayed arm acknowledgement, it sends a setpoint only if the corresponding input is still current. The host re-sends a heartbeat when the telemetry stream is quiet for 1 s because the robot streams to the last peer that spoke to it. While the browser is sending commands in Robot mode, MAVLink also requests a 45-second stay-awake hold, renewed at most every 15 seconds. The hold expires after closing the page and has no effect on the motion lease.
- **Page.** All telemetry is checked before it reaches a transform or uniform (NaN/Infinity hold the last good value); a stale stream shows `NO DATA (stale Xs)` and the robot holds its last pose. The debug panel shows the stream source.
- **Debug log.** `python scripts/teleop_web.py --host <robot> --debug-log /tmp/teleop.jsonl` writes JSON lines (host monotonic `t`, epoch `wall`, `kind`): `rx` (every MAVLink message: `msg`, `time_boot_ms`/`time_usec`, fields), `tx_setpoint`, `tx_arm`, `tx_stop`, `ack`, `refusal`, `statustext`, `reassert`, `http_cmd` (each browser `/cmd`) and `telemetry` (the SSE payload at 5 Hz). A queue and a writer thread keep it off the control path; a full queue drops lines.

### Floor patterns

The **Floor pattern** toggle shows a separate layer of observations from the four downward-looking Quad RGB spots. The dashboard host projects the spots into the local odometry frame, keeps the latest 512 observations and shares them with newly connected viewers. **Clear map** also clears this layer. The simulator samples the painted floor at the sensor acquisition pose.

On the robot, the dashboard records the first valid four-code observation and subsequent changes at nearby, bracketed poses. The MAVLink timestamp is the report time. A change to the sensor illumination starts a new baseline for detecting changes. A uniform surface can report the same code throughout and leave a single observation. Without a measured `quad_palette` in the calibration file, map colours distinguish raw codes. A palette maps each reported byte to an RGB triple.

`GET /map/floor` exports the observation timestamp, four spot positions in metres, raw codes, RGB and illumination mode when available. `epoch` and `after` can request just the rows newer than a previous snapshot. This layer tracks observed ground patterns relative to local odometry. Localization and motion control continue to use their existing inputs.
