# PR split plan: cutting feat/wifi-link into reviewable PRs

feat/wifi-link (PR #134, ~640 files, 215 commits) is too large to review. This plan cuts it
into ordered PRs; each is green on CI and independently useful, per AGENTS.md (one reviewable
PR per functional increment, at most two open implementation PRs, keep main CI green).

## Merge order

| # | Title | Scope | Key commits (from wifi-link-commits.txt) | Depends on |
|---|-------|-------|------------------------------------------|-----------|
| 1 | Shared firmware base and driver layout | Move hardware drivers into `firmware/core/drivers/`; shared native core baseline; Wi-Fi patch base | `9ff8eb7` Move hardware drivers into firmware/core/drivers; `98bdd44` Make Wi-Fi + motion the standard hardware build; `764efca` Fix the Wi-Fi patch hunk count | — |
| 2 | Wi-Fi standard image + Link TCP + OTA | Wi-Fi provisioning, Link TCP auth, OTA to inactive slot, USB installer | `5742071` Serve OpenMBot Link over authenticated TCP on Wi-Fi; `fd170be` Harden Link TCP; `e6ef50b` Add authenticated Wi-Fi OTA; `f41d19b` Fast USB installer; `516d55f` keyboard teleop + Wi-Fi startup | 1 |
| 3 | Physical motion, odometry and encoders | Shield motion authority, native odometry, RAM recording, encoder fixes | `b00fd23` Drive the physical mBot2 shield from the native motion authority; `b846ac6` body-frame speeds; `5d3d615` native odometry and RAM recording; `9da64d6` tolerate missed encoder poll; `ee3e8a1` wheel odometry on physical build | 1 |
| 4 | LED driver and robot-state lights | Native CyberPi LED PWM/AW9523B driver, led.py, robot-state LED patterns, car-style lights | `59a07e1` LED PWM driver + led.py; `c5d5729` binary code modulation; `fbe5ffe` camera-verified channel map; `a64c9a3` robot-state LED patterns; `f000281` car-style lights; `8f331cf` LED presets | 1 |
| 5 | MAVLink 2 M1–M3: telemetry, motion, signing | MAVLink heartbeat/telemetry over UDP, motion commands, signing | `b86b2c6` MAVLink M1 heartbeat and read-only telemetry; `3876ba1` pymavlink telemetry monitor; `14f1f07` heartbeat-only broadcast until ground station talks; M2 motion and M3 signing stages | 2, 3 |
| 6 | Power management, power state, POST | Battery voltage read, power state machine, power-on self test | `0ee71fc` Read battery voltage (shield cmd 0x71); power management and POST commits in feat/wifi-link | 1, 3 |
| 7 | Drivers: IMU fusion, encoders, mBuild push modes | IMU gyro/fused odometry, SCALED_IMU/ATTITUDE, mBuild enumeration and push modes, driver registry | `08bd2c4` Read the onboard IMU: gyro-only and fused odometry; `94d9b0c` IMU FIFO packets; `b55d5ff` driver registry; `365f54b` wire drivers into acquisition loop; `735d7b6` mBuild chain enumeration; `01dc821` pipeline mBuild sensor requests; `3557eaa` mBuild discovery filtering | 3 |
| 8 | Audio | Microphone/audio driver and acquisition integration | audio driver and related commits in feat/wifi-link | 1 |
| 9 | Host apps on MAVLink | Teleop and diagnostic tools speaking MAVLink; browser teleop app | `642a8f0` browser teleop app with real key/pointer press-release; `e24c8ed` teleop_web reconnect; `1735596` test teleop_web reconnect; `98db099` gamepad and phone touch joystick; `9b361f7` gamepad quick start | 2, 5 |
| 10 | Foxglove dashboard + Lichtblick layouts | Browser dashboard adapter (Foxglove SDK, MCAP), Lichtblick layouts, URDF over HTTP | `e9825c9` Browser dashboard adapter; `36ae52d` Lichtblick layouts; `e101b6c` serve robot URDF over HTTP; `df2652e` Roadmap: browser dashboard | 5 |
| 11 | Robot model single source + ROS twin | URDF as single source, mBot2 digital twin, ROS 2 launch, twin reconnect | `2e5c1b2` mBot2 digital twin: URDF, Wi-Fi backend, twin launch; `b7169a0` twin backend reconnect; `da919db` twin.sh without TTY; `92505c3` twin match 0.85 m/s limit | 3, 5 |
| 12 | 3D web teleop, PWA, WebXR, simulator arena, sparse map, docs | WebXR/simulator arena work, sparse map, docs/ updates | web teleop 3D and PWA commits, simulator arena, sparse map, docs/ in feat/wifi-link | 9, 10, 11 |

Vendored assets (three.js) ship either as a separate small PR before #12 or as the first
commit of #12 so the web PR stays reviewable.

## How to cut

The history interleaves features, so cherry-picking commits would drag unrelated changes.
Instead, for each PR *n*:

1. Create a branch from current main.
2. Check out the listed paths from feat/wifi-link:
   `git checkout feat/wifi-link -- <paths>`
   (e.g. PR 4: `firmware/core/drivers/led*`, `firmware/core/led.py`, related tests).
3. Resolve only the shared-file deltas this PR needs (see Risks).
4. Run the host tests; keep CI green before opening the PR.
5. Open one PR, merge, then start the next. At most two open implementation PRs per AGENTS.md.

## Risks: shared files

These files are touched by many features and will conflict if cut late:

- `firmware/core/native_core.c` — motion, Link, OTA, mBuild, drivers all touch it.
  Land the shared base (PR 1) first with the common skeleton; each later PR adds only its own
  section via a scoped checkout.
- `firmware/core/native_mavlink.c` — MAVLink stages M1–M3. Land all MAVLink work in one PR (#5)
  rather than splitting across stages.
- `scripts/teleop_web.py` — teleop features (keyboard, gamepad, reconnect) all edit it.
  Cut the whole file in one PR (#9); do not split teleop web across PRs.
- `firmware/core/micropython-v1.29.0-*.patch` — the Wi-Fi patch is shared by Wi-Fi, Link and
  motion builds. Land the patched baseline in PR 1/2; later PRs must not re-touch the patch.

General rule: land the shared base first, then cut feature paths. If a shared file must change
for two PRs, the earlier PR lands the common part and the later one extends it, so diffs stay
additive and reviewable.