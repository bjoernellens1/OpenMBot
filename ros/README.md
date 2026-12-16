# OpenMBot ROS 2 Jazzy bridge

The host bridge runs the OpenMBot simulator and shared dead-reckoning mapper. RViz shows the occupancy map, odometry trail, sonar cone and frames. The bridge accepts commands for simulation only. This is the ROS portion of G2. [Issue #6](https://github.com/bjoernellens1/OpenMBot/issues/6)

## Build and run

Use Ubuntu 24.04 with ROS 2 Jazzy Desktop, `python3-colcon-common-extensions` and `python3-pip`. From the repository root in Bash, install the SDK into an isolated directory and build the ROS package with the same Python as Jazzy.

```bash
source /opt/ros/jazzy/setup.bash
g2_ws=$(mktemp -d)
python3 -m pip install --target "$g2_ws/sdk" .
export PYTHONPATH="$g2_ws/sdk${PYTHONPATH:+:$PYTHONPATH}"
colcon --log-base "$g2_ws/log" build --base-paths ros/openmbot_ros \
  --build-base "$g2_ws/build" --install-base "$g2_ws/install"
source "$g2_ws/install/setup.bash"
printf 'Workspace is %s\n' "$g2_ws"

export ROS_DOMAIN_ID=63
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
ros2 launch openmbot_ros sim.launch.py
```

Use `rviz:=false` for a headless run. In a second terminal, source `/opt/ros/jazzy/setup.bash` and use the same domain and discovery settings. Send planar velocity commands, then press Ctrl-C to let the last command expire. Use the stop service for a separate, immediate stop while the bridge is running. Stop the bridge and relaunch to reset pose and map.

```bash
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=63
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/TwistStamped \
  '{header: auto, twist: {linear: {x: 0.2}, angular: {z: 0.3}}}'
ros2 service call /openmbot_bridge/stop std_srvs/srv/Trigger '{}'
```

Run the smoke from the repository root in the second terminal while the bridge is running in a fresh session with no other command publisher. It checks DDS topics and their common acquisition stamp, map contents, TF authority, sonar no-return, command acceptance and rejection, expiry after losing the publisher, and explicit stop against an in-flight command.

```bash
python3 ros/openmbot_ros/test/smoke.py
```

The installed bridge passed this smoke in the OSRF Jazzy Desktop container with local DDS discovery. RViz received and displayed the occupancy grid under Xvfb with Mesa software rendering. [ROS Jazzy container images](https://discourse.openrobotics.org/t/ros-jazzy-docker-images/37879)

## Read-only stock telemetry

Install the SDK with `python3 -m pip install --target "$g2_ws/sdk" '.[stock-usb]'` in the build steps above. Start the stock reader with an explicit local serial port.

```bash
ros2 run openmbot_ros stock_reader --ros-args -p port:=/path/to/serial-port
```

In another terminal on the same ROS domain, inspect the two topics.

```bash
ros2 topic echo /openmbot_stock/joint_states
ros2 topic echo /openmbot_stock/sonar/front
```

The reader requests samples at a nominal 5 Hz. Joint state positions report the forward-positive left and right wheel angles in radians. The range message reports metres in `sonar_link`. Both messages share a ROS system timestamp derived from host receipt. An unavailable echo publishes `NaN`. The `sonar_field_of_view_rad` parameter supplies the beam width, with a provisional 30° default. The software accepts SDK range values from 0.03 m up to 3 m, exclusive. [Makeblock Python input API](https://support.makeblock.com/hc/en-us/articles/20072497351063-Input-modules) · [REP-117](https://github.com/ros-infrastructure/rep/blob/master/rep-0117.rst)

The stock reader exposes wheel angles and range. The simulator launch provides the demonstrator's map, odometry, TF, IMU and command path. The stock reader quits after an exchange failure so a new session starts only on an explicit restart. Run the stock witness from the repository root in an isolated ROS domain after sourcing the installed overlay.

```bash
python3 ros/openmbot_ros/test/stock_pty.py
```

The installed witness passed on Jazzy with pySerial 3.5. It uses a synthetic F3 peer over a POSIX pseudoterminal. It checks read-only requests, signed wheel angles, valid and missing sonar, shared timestamps and nonzero exit after serial detachment. Physical stock qualification stays in the deferred bench work.

## Read-only native telemetry

Install the SDK with the same `stock-usb` extra and build the ROS overlay as above. With a native OpenMBot Link peer ready on a local serial endpoint, run the native reader.

```bash
ros2 run openmbot_ros native_reader --ros-args -p port:=/path/to/virtual-serial
```

In another terminal on the same ROS domain, inspect the sensor topics.

```bash
ros2 topic echo /openmbot_native/joint_states
ros2 topic echo /openmbot_native/sonar/front
```

The reader publishes forward-positive wheel angles in radians and sonar in metres. Both messages share a timestamp derived from host receipt. An unavailable sensor publishes `NaN` in its field, including when its peer lacks that sensor. An exchange failure ends the session. Restart the reader explicitly to reconnect.

### Native QEMU witness

On Linux, build the public USB-only image and use an isolated ROS domain with the Jazzy overlay and pySerial installed. From the repository root, set `flash` and `qemu` to the absolute paths of the public emulated flash and Espressif QEMU binary. The witness starts its own reader and virtual mBuild peer. [Public QEMU image recipe](../docs/PUBLIC-QEMU-IMAGE.md)

```bash
(
  set -e
  native_qemu=$(mktemp -d)
  cp "$flash" "$native_qemu/flash.bin"
  python3 -c 'from pathlib import Path; import sys; from scripts.qemu_mbuild_smoke import _stage_link; _stage_link(Path(sys.argv[1]))' "$native_qemu"
  (
    cd "$native_qemu"
    exec "$qemu" -nographic -machine esp32 -m 4M -monitor none -nic none \
      -serial unix:console.sock,server=on,wait=on -serial null \
      -serial unix:mbuild.sock,server=on,wait=off \
      -drive file=flash.bin,if=mtd,format=raw
  ) > "$native_qemu/qemu.log" 2>&1 &
  qemu_pid=$!
  cleanup_qemu() {
    kill "$qemu_pid" 2>/dev/null || true
    wait "$qemu_pid" 2>/dev/null || true
  }
  trap cleanup_qemu EXIT
  PYTHONPATH="${PYTHONPATH:+$PYTHONPATH:}$PWD" python3 ros/openmbot_ros/test/native_qemu.py \
    --uart0 "$native_qemu/console.sock" --uart2 "$native_qemu/mbuild.sock"
)
```

The witness checks signed wheel angles, valid and missing sonar, partial encoder replies, shared DDS timestamps, and read-only Link traffic. It detaches the virtual serial port during an outstanding request and checks that the reader exits without publishing another sample.

## Digital twin

For a physical robot already connected to the web dashboard, use the [MAVLink mirror](../docs/MAVLINK.md#sharing-a-robot-connection) to run RViz without taking ownership of the robot stream.

`launch/twin.launch.py` shows the mBot2 URDF (`urdf/mbot2.urdf.xacro`, `base_footprint` → `base_link` → wheels, caster, `sonar_link`, `imu_link`) animated by `/joint_states` and `odom` → `base_footprint` TF. Arguments: `backend:=sim|robot`, `host`, `protocol:=mavlink|link` (default `mavlink`; ROS parameter `protocol`, `port` 0 = protocol default), `key` (default `~/.config/openmbot/link.key`), `allow_motion:=false`, `rviz:=true`, `foxglove:=false` (foxglove_bridge on port 8765). The `sim` backend is the bridge above with wheel joints added. The `robot` backend (`robot_bridge`) reads encoders and sonar over Wi-Fi via `connect_robot` (MAVLink 2 by default, Link TCP with `protocol:=link`), publishes `/joint_states`, `/odom`, TF and `/sonar/front` at 20 Hz (with MAVLink also `imu/data`, orientation only, from `ATTITUDE`, and `battery` voltage) and integrates diff-drive odometry from wheel deltas. It moves the robot only with `allow_motion:=true`: it arms on the first nonzero `/cmd_vel` (TwistStamped) or `/cmd_vel_unstamped` (Twist), renews a 0.3 s command on each message, clamps to the Link limits, and stops on a zero command, after 0.3 s without commands, or through `/openmbot_bridge/stop`. A refusal re-arms on the next command.

`scripts/twin.sh` runs everything in a throwaway `docker.io/osrf/ros:jazzy-desktop` podman container (`--net=host`, repo and `~/.config/openmbot` mounted read-only). It apt-installs `ros-jazzy-xacro` and `ros-jazzy-foxglove-bridge` at start, so the first run needs network. It defaults to `rviz:=false foxglove:=true`; open Foxglove at `ws://localhost:8765`. Wayland or X11 sockets are passed through for `rviz:=true`.

```bash
scripts/twin.sh backend:=sim
scripts/twin.sh backend:=robot host:=<robot-ip> allow_motion:=false
```

Drive with `teleop_twist_keyboard` from a second container sharing the network and domain:

```bash
podman run --rm -it --net=host -e ROS_DOMAIN_ID=63 -e ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST \
  docker.io/osrf/ros:jazzy-desktop bash -c 'source /opt/ros/jazzy/setup.bash && \
  ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r cmd_vel:=/cmd_vel_unstamped'
```

Verified in the Jazzy container: colcon build, `check_urdf`, sim backend topics (`/joint_states`, `/odom`, `/tf`, `/robot_description`) and wheel angles advancing under `/cmd_vel_unstamped`, `test/smoke.py`, and the foxglove port. The robot backend logic is unit-tested with a fake robot (`python -m pytest ros/openmbot_ros/test/test_twin_core.py`); it has not been run against hardware.

## Gazebo physics bench

The optional [Gazebo Harmonic bench](../sim/gazebo/README.md) runs the shared
mBot2 geometry with rigid-body dynamics and produces sensor traces for replay.
Its Jazzy bridge publishes the simulation clock, IMU, wheel joints and overview camera.

## ROS contract

| Topic | Type | Rate | Frame |
| --- | --- | --- | --- |
| `/odom` | `nav_msgs/Odometry` | 20 Hz | Pose in `odom`, twist in `base_link` |
| `/imu/data_raw` | `sensor_msgs/Imu` | 20 Hz | `base_link` |
| `/sonar/front` | `sensor_msgs/Range` | 20 Hz | `sonar_link` |
| `/map` | `nav_msgs/OccupancyGrid` | 5 Hz, transient-local | `odom` |
| `/tf` | `tf2_msgs/TFMessage` | 20 Hz | `odom` → `base_link` |
| `/tf_static` | `tf2_msgs/TFMessage` | Startup, transient-local | `base_link` → `sonar_link` |

The bridge owns both TF edges. The simulated sensor origin is the chassis center, and axes follow X forward, Y left, Z up. The static sonar transform is identity. The `/map` topic uses `odom` coordinates because the mapper builds a local grid from dead reckoning. Messages from one model sample share its system-time acquisition stamp. A steady clock drives simulation and command lifetimes. Run clients on the same clock with `use_sim_time` disabled. [REP-103](https://www.ros.org/reps/rep-0103.html) · [REP-105](https://www.ros.org/reps/rep-0105.html)

Odometry provides X, Y and yaw from the shared estimator, plus forward and yaw rates from the simulator. The demo assigns these components diagonal variances of `1e-4` in the corresponding squared SI units, with `1e6` on unused axes and zero cross terms. The model IMU exposes ideal yaw rate and lateral acceleration with assigned variances of `1e-6 (rad/s)²` and `1e-4 (m/s²)²`. It has no orientation estimate and sets `orientation_covariance[0]` to `-1`. The unused gyro and acceleration axes have placeholder zero values with variance `1e6`. Consumers should configure the two provided axes explicitly. This output represents planar kinematics without a gravity or sensor-noise model. [Jazzy IMU definition](https://raw.githubusercontent.com/ros2/common_interfaces/jazzy/sensor_msgs/msg/Imu.msg)

Sonar reports the nearest simulated echo within the 30° beam and the 0–3 m model range. No detected echo publishes `+Inf` with variance unspecified. Occupancy cells use row-major order from the lower-left origin with `-1` for unknown and `0`–`100` for occupancy. [REP-117](https://www.ros.org/reps/rep-0117.html)

Use one `/cmd_vel` publisher per simulator. The command subscriber uses best-effort delivery with depth 1. It accepts finite `linear.x` up to ±0.5 m/s and `angular.z` up to ±2 rad/s, with other components zero and a `base_link` or empty frame ID. Each stamp must be newer than startup, the most recent accepted command and the most recent stop-service cutoff. Future stamps and commands aged 250 ms or more are rejected. The SDK receives only the remaining lifetime, which also bounds motion after a publisher disappears. A fresh zero command or the stop service stops the simulator. A new valid command can resume it.

## Message stamps from device time

`robot_bridge` (physical robot over Link TCP) stamps JointState, Odometry, Range and TF with the sample's device
acquisition time converted to the host clock when the firmware advertises timestamps (`SensorSample.clock_domain ==
"device_synced"`, see [docs/TIMING.md](../docs/TIMING.md)); otherwise it uses the receipt time. The stock/USB reader and the simulator keep host-receipt stamps.
