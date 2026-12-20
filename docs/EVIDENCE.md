# OpenMBot bench and simulation evidence

These captures document the Connected testing branch and the mBot2 bench used on December 16, 2026. Each section identifies the data source and the limits of the result. The public [0.1.0rc2 firmware preview](https://github.com/bjoernellens1/OpenMBot/releases/tag/testing/0.1.0rc2) comes with a checksum and app-slot installation scope.

## Physical mBot2

### Wi-Fi dashboard and 6DoF pose

The browser below was connected to the physical robot over MAVLink 2. The robot was stopped at the end of the contact session. Status, wheel data and the range indicator came from the hardware. This capture does not establish carried-position accuracy.

![Live Wi-Fi teleoperation dashboard showing the physical mBot2](img/teleop-physical-wifi.png)

Two floor-referenced webcam turns measured 37.9° and 39.0°. Fused yaw measured 41.1° and 40.1° for those turns. Pose-only full turns later agreed with the calibrated camera within 1.4–2.1°. Sweeps with pauses showed 7.2–8.0° disagreement. The [camera comparison](evidence/2026-12-16/camera-keypoint-results.json) and [calibrated odometry results](evidence/2026-12-16/calibrated-odometry.json) cover one robot and one camera setup.

On the stand, the calibrated image stopped the wheels on an explicit stop, lease expiry, host silence and a closed command socket. Each test ended disarmed and the device refused a drive request before a fresh arm. [Raised-wheel stop evidence](evidence/2026-12-16/README.md#raised-wheel-motion-stops).

### Sonar and onboard SLAM

These wall segments were exported from actual onboard sweep snapshots. Coordinates are local to the corresponding map generation. The [wall cycles](evidence/2026-12-16/onboard-slam-wall-cycles.json) and [short baseline revisit](evidence/2026-12-16/wall-revisit-summary.json) cover repeat observations without independent surveyed wall positions.

![Wall segments exported from physical onboard sonar sweeps](img/physical-onboard-slam-walls.png)

### Raw IMU and bumper contact

Watch the [webcam clip of the straight, oblique and rear approaches](img/physical-wall-contact.mp4). All three bumper contacts are visible in the recordings. The front and oblique approaches used a 0.43 m/s command. The rear approach used 0.26 m/s. Forward acceleration clipped at −2 g during the front and oblique hits. The rear hit recorded about +1.97 g along the same sensor axis. The passive detector emitted no contact event. A lighter pivot at the wall and a separate aborted approach are labeled independently in the [raw recording collection](evidence/2026-12-16/README.md).

![Raw accelerometer traces from three physical wall contacts](img/physical-contact-imu.png)

[Front webcam still](img/physical-wall-straight-2.jpg) · [Oblique webcam still](img/physical-wall-right-oblique-2.jpg) · [Rear webcam still](img/physical-wall-rear.jpg)

### Acoustic contact recording

The webcam microphone recorded a rear bumper contact and a clear-floor stop, both commanded at 0.15 m/s. The strongest 2 ms burst in the 1–10 kHz band was −39.6 dBFS for the hit and −51.4 dBFS for the stop, a difference of 11.8 dB in this pair. Neither recording clipped. Audio was recorded at 48 kHz, with 20.8 µs between samples. Capture did not measure audio-to-IMU clock offset. See the [analysis settings and RMS traces](evidence/2026-12-16/contact-acoustic.json).

![Measured band energy around the strongest window in each acoustic recording](img/physical-contact-acoustic.png)

### RViz over the local MAVLink mirror

The ROS twin received live quaternion odometry from the dashboard's single robot connection. RViz was a passive receiver. The browser remained connected.

![RViz showing the real robot's mirrored MAVLink pose](img/rviz-physical-mavlink.png)

## Simulation

[Desktop dashboard](img/teleop-desktop.png) · [Phone layout](img/teleop-phone.png) · [Phone landscape](img/teleop-landscape.png) · [Tablet](img/teleop-tablet.png) · [Ultrawide](img/teleop-ultrawide.png). These screenshots use the browser simulator.

![Gazebo physics viewport showing the procedural mBot2 in the gravel scene](img/gazebo-physics-viewport.png)

The plotted navigation run is the Gazebo A-detour trial with seed 42. The robot reached the goal with 7.46 cm true position error, at least 24.27 cm clearance and zero recorded contact samples. The [Gazebo world, sampled trace and metrics](evidence/2026-12-16/gazebo-detour.json) are included. This trial belongs to the Gazebo-only navigation preview.

![Gazebo navigation detour plotted from the simulation log](img/gazebo-nav-detour.png)

### Lichtblick telemetry

The OpenMBot Foxglove bridge streamed the simulator's robot model, sonar and motion telemetry into Lichtblick during a turn. [Drive layout](img/lichtblick-drive.png) · [Diagnostics layout](img/lichtblick-diagnostics.png).
