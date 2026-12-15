# Onboard behavior engine

The mBot2 reacts to its surroundings even when the browser is closed. A native C FreeRTOS task on the CyberPi reads timestamped sensor snapshots, updates a small behavior state machine, and publishes expression requests to the existing device drivers. The browser mirrors the state and can change preferences. Sound synthesis, animation timing, and event decisions run on the robot.

## Input and expression

| What the robot detects | Proposed expression |
| --- | --- |
| Idle, button press, or joystick tap | Slow blinks and a low rear light pulse at rest. A button can trigger a chirp, a smile, and a brighter light pulse. |
| Changing floor color or a new nearby object | A curious glance on the LCD, a short rising chirp, and accents on the rear strip or sonar eyes. Physical color drives the animation only after calibration. |
| An object within parking range | A short, soft tone whose cadence increases with proximity. Sonar eyes can pulse at the same cadence if enabled. A single stale or missing stream goes quiet. |
| Sharp external sound, such as a clap | Widen the animated eyes and flash a short light pulse during the cooldown. The single microphone detects level and onset. Direction remains unknown. |
| Picked up, tilted, or bumped | Use IMU and motion evidence to animate a startled face and a brief sound. A lifted or unstable chassis inhibits expressive movement. |
| Driving, slipping, or stopping | Animate focus or concern using commanded and observed motion. Preserve the existing brake, turn, and fault indicators. Slip evidence can drive a face and discourage expressive motion. |
| User-selected celebration or nervous expression | Combine face, LEDs, and a C-synthesized sound motif. In a supervised demo, request a small bounded yaw gesture that reads as a wiggle or shake. Request a brief wheel-spin gesture only in explicit stand mode. |
| Low battery, maintenance, a fault, or emergency stop | Present the status clearly on the LCD and lights. Cancel expressive movement immediately and suppress competing effects. |

## Runtime and authority

- Run the behavior task at an initial 50 Hz with a monotonic deadline. Consume cached sonar, wheel, IMU, power, controls, and floor data with source-specific freshness. Use fixed-size state and coalesce repeated events. Measure task runtime before raising the rate.
- Use explicit states with dwell, hysteresis, and per-event cooldowns. Treat mood as a presentation state that decays to neutral. Track which input triggered each transition so the behavior can be replayed and tuned.
- Give each output an owner and an expiry. Hardware faults and mandatory indicators take priority, followed by user driving feedback, proximity cues, and ambient expression. Reuse the CyberPi LCD presenter, rear strip, sonar eyes, and the C audio synthesizer. Write changed frames only and preserve the floor-sensor illumination required for accurate readings.
- When listening is enabled, use the audio task's microphone blocks for a noise floor, transient envelope, and a few band energies. Keep these features local. Gate reactions while the robot plays a sound and for a short measured decay afterward. A calibration sweep can temporarily capture PCM with the robot held still, then report response, clipping, and decay measurements.
- The engine can request a motion gesture only in an explicitly enabled supervised demo with fresh sensor evidence. Route it through the existing motion authority with a finite lease, speed and acceleration caps, and normal IMU, stall, and wheel-slip safeguards. STOP, manual input, chassis instability, stale data, and a conflicting owner cancel the gesture. Wheel-spin stays limited to an explicit stand demo. A wheelie needs separate pitch-control and bench qualification.
- Send a timestamped behavior state and presentation events over existing MAVLink diagnostics at a bounded rate. These messages let the dashboard replay or mirror what happened while pose and commands retain their existing priority.

## Delivery order

| Increment | Acceptance |
| --- | --- |
| Onboard parking tone | Signed opt-in, fresh sonar, distance-dependent cadence, and sine envelope from the C audio task. Check stale data, mute, audio contention, and link expiry. Record the robot's own speaker on its microphone while stopped to tune pitch and gain. |
| Motor-free personality | Deliver idle, curious, happy, and startled expressions through the LCD, speaker, rear strip, and sonar eyes. Demonstrate button, obstacle, and sound reactions with the browser disconnected. Check that the robot does not react to its own sounds. |
| Supervised gestures | Demonstrate a single bounded wiggle and stop/cancel cases. Add more gestures only after physical qualification of motion and stand modes. |
| Timing and tuning | Timestamp sensor acquisition, behavior decision, and physical output. Target a warm sonar-to-audio onset within 50 ms after a usable sample. Measure cold audio separately, check the poll budget, and report control-loop and pose-stream p95/p99 under combined listening, display, and audio load. |
