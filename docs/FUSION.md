# Multi-sensor fusion: synchronized streams, features, events, estimators

Status: host-side recorder, features, events and replay. The impact replay below uses physical contact recordings.
Thresholds in `EventConfig` remain starting values.

## Layers

```
synchronized streams -> features -> events -> estimators
(device clock)          (numpy)     (confidence) (odometry EKF, SLAM v3 walls, stuck detector)
```

| Layer | Code | Runs |
|---|---|---|
| Streams on one device clock | `scripts/record_session.py`, `openmbot/session_recording.py` (`.omsession`), `openmbot/clock_sync.py` | host |
| Features | `openmbot/sensor_features.py` (numpy only) | host; cheap parts marked in the module |
| Events | `openmbot/sensor_events.py` (`analyze(data)`, `EVENT_COST`) | host now, device for the cheap events |
| Test data | `openmbot/sensor_synth.py` (70 s scenario with ground truth) | tests |

## Physical impact and wheel reliability replay

The [published contact recordings](https://github.com/bjoernellens1/OpenMBot/tree/main/docs/evidence/2026-12-16)
can be supplied with `python scripts/replay_impact_fusion.py --recordings /path/to/2026-12-16`.
The command runs two copies of the ground-constrained 6DoF estimator on the same recorded inputs.
A confirmed shock with fresh wheel motion starts a 0.5 s hold. Each propagation interval that
starts during the hold uses the estimator's existing missing-wheel path. Position holds and the
estimator increases its position covariance. Gyro-based attitude propagation continues.

The development set produced one hold in each of four contacts and zero holds in five no-contact
recordings. The four contact replays withheld 0.37–9.21 cm of raw encoder-indicated travel.
Final position variance was 1.14–1.69 times nominal, and both estimators produced identical
quaternions. The final positions differed by at most 2.74 mm. Without independent position truth,
these are measurements of the response to the gate. The replay uses the IMU events because the
published webcam audio and raw IMU were recorded in separate trials.

## What each sensor contributes

| Sensor | Native rate / path today | Contributes |
|---|---|---|
| Microphone (ES8218E, 16 kHz) | `mic_read` over the REPL only; no stream, no stamp | motor whine pitch (speed check, load), strain noise, impact transients, floor texture (speed-normalised high band), room acoustics |
| IMU | chip 200 Hz FIFO, history 50 Hz, MAVLink `SCALED_IMU` 50 Hz (ms stamps, FRD) | impulses, gravity-free vibration, tilt (lifted), gyro vs wheel yaw (slip) |
| Encoders | `WHEEL_DISTANCE` 20 Hz, `ODOMETRY` 20 Hz | commanded vs real speed (stall), pitch-speed map |
| Sonar | `DISTANCE_SENSOR` 10 Hz | range rate vs wheel speed (no progress), wall contact point |
| Quad colour | `OPENMBOT_STATE.colour` raw bytes, on change at most 10 Hz, byte meaning unmapped | line crossings: the time differences over the 4 spots give the line angle (heading) |
| Battery / power | `SYS_STATUS`, `OPENMBOT_POWER` 1 Hz | supply sag under load as a weak stall cue |
| Commands | recorded by the recorder (host side) | the reference every residual is computed against |

## Timing and sync requirements

- One clock: device `esp_timer` microseconds ([TIMING.md](TIMING.md)). Every stored MAVLink datagram carries the host receipt time
  and the recorder logs the TIMESYNC fit once per second (`clock` event); `load_session` maps everything onto device time using
  the final fit, so the offset and drift are the best of the whole session. Residual about 1-2 ms on Wi-Fi.
- Impact fusion needs audio and IMU within about 20 ms of each other. The IMU is stamped within about 5 ms (50 Hz decimated; ms resolution in
  `time_boot_ms`). Audio has **no device stamp today** (see below), so `analyze` estimates the audio pipeline latency from the
  coincident audio-IMU impact pairs (`audio_lag_s`) and applies it; that needs at least 3 impacts, so the first bench session
  must contain 5 or more taps.
- Pitch vs wheel speed needs only about 50 ms (speed varies slowly); stall needs 0.4 s. Line crossings need the colour stamps within
  about 1 ms (a 22 mm spot row at 0.2 m/s spans 110 ms; 1 ms is 0.2 mm).
- `SCALED_IMU` at 50 Hz sees vibration only below 22 Hz; the 5-50 Hz band is clipped to what the stream carries (the loader and
  `vibration_band_power` do this). Wider band needs the native 200 Hz FIFO (42 Hz DLPF), see roadmap.

## Microphone path (survey)

- Driver `firmware/core/drivers/audio.c`: I2S1, ES8218E codec at I2C 0x10, 16 kHz s16 mono (right slot), 10 ms DMA blocks (`AUDIO_BLOCK`),
  capture ring 16384 samples (1 s) in PSRAM; the audio task writes it at `audio_ring_write(&mic_ring, ...)` (about line 463) and counts
  `mic_overruns`. The mic runs only while used and stops 5 s after the last API call ([AUDIO.md](AUDIO.md)).
- Readers: `native_core.mic_read(n, flush)` and `mic_level()`, both MicroPython. They need the USB REPL (maintenance mode: motion disarmed, Wi-Fi
  MAVLink unavailable, the maintenance timer cuts after 60 s without output). `mic_read` returns no timestamp.
- Audio stream port 7449 carries speaker PCM host -> robot only (`openmbot/speech.py`); there is **no mic stream** and no Link or MAVLink message carrying audio.
- Consequence: with current firmware a synchronized mic recording is impossible (mic on USB, everything else on Wi-Fi at the same time); only an
  audio-only capture over USB is possible (`record_session.py --audio usb`, at most 50 s per call, device stamp = `ticks_us` before each read,
  30-bit wrapping, a few ms of read latency; the REPL has to be reset afterwards). That is enough for pitch-vs-commanded-speed with
  the robot on a stand, not for impact fusion.
- **Minimal firmware addition (not made here; the audio driver belongs to the integration session):** extend the audio stream port with a mic mode.
  New client ops `0x06 MIC_START (rate u16)` and `0x07 MIC_STOP`; while started the audio task, right after each `audio_ring_write`, queues the block
  with `t_us = esp_timer_get_time() - frames * 62.5 us` (time of the first sample, upper-bound by the DMA read latency, about one block) and a running sample
  index. Server -> client record: status byte `0x10`, `t_us` u64, `index` u32, s16le PCM, up to 1024 bytes (about 500 samples = 31 ms), same HMAC framing. Rate
  32 KB/s, well below TCP over Wi-Fi; flow control by dropping (count `mic_overruns`), never blocking the audio task. The host side is already
  written: `record_session.py --audio wifi` (`mic_stream_loop`, `parse_mic_record`), untested against firmware. Coding the one-sample-index
  field lets the loader refit the true sample rate (I2S clock drift) from the chunk stamps. Cost: one memcpy per 10 ms block and one `esp_timer_get_time`.
- Optional second step (device-side features, no raw audio): the audio task computes 8 Goertzel bins plus the energy-onset detector per 4 ms block
  and publishes them as a private MAVLink message at 20 Hz (`OPENMBOT_AUDIO`: band powers, onset flag with stamp). Then all fusion inputs
  arrive on the MAVLink stream with the existing stamps and no raw stream is needed.

## Recording (`scripts/record_session.py`)

One `.omsession` file (append-only records, flushed every second, a crash keeps all but the last second): META json, every MAVLink datagram as received
(IMU, ATTITUDE, ODOMETRY, WHEEL_DISTANCE, DISTANCE_SENSOR, OPENMBOT_STATE/POWER/HW, TIMESYNC) with the host time, `clock` fits, `command`, `segment` and
operator `label` events, and `AUDIO` chunks (s16le with device time of the first sample). `load_session(path)` returns `SessionData` on the device
clock. Raw datagrams are stored rather than decoded values so a decoder fix applies to old recordings.

### Bench protocol

Preconditions: robot on Wi-Fi, one Link client only (stop the dashboard and teleop), charged battery, quiet room, someone at the power switch for
anything that moves. Without `--drive` the recorder sends no motion or stop commands. A driven segment
expires its final setpoint by the segment boundary and explicitly stops before the next operator prompt.

1. Stand, wheels free, observe only, 60 s: `record_session.py --host H --out stand_idle.omsession --label stand_idle --seconds 60`; do not touch it. Gives the noise floor of IMU and (later) mic.
2. Stand, scripted speeds: `--protocol stand --drive --audio usb|wifi` (about 150 s). Ten speed steps 0.05-0.5 m/s give the speed -> pitch map (`fit_pitch_speed`), then forward, reverse, spins, a gentle one-wheel squeeze (type `hand_stall` when you squeeze: the pitch must drop and strain noise rise),
   then 5 fingertip taps on the chassis (type `bump` at each: they give the audio lag).
3. Floor, clear 2 m: `--protocol floor --drive` (about 100 s): speed ramp, reverse, spins, a tape line across the path (4-spot crossing; measure the spot spacing and set `spot_y_m`), a wall approach at 0.3 m (press-in = stall + wall point), a light box bump, and a floor change (type `surface`).
4. Free labelled runs: omit the protocol and type labels as things happen: `wall_push`, `bump`, `lifted`, `stuck`, `carpet`.
5. Analyse: `from openmbot.session_recording import load_session; from openmbot.sensor_events import analyze; a = analyze(load_session("x.omsession"))`; compare `a.events` with the typed labels, tune `EventConfig`.
6. Audio over USB is a separate step: the maintenance timer cuts at 60 s without output, so `--audio usb` records up to 50 s per call into its own file.

## Events and where they can run

`EVENT_COST` in `sensor_events.py` states per event where it can run; summary (MIPS are estimates for the 240 MHz LX7, not measured):

| Event | Rule (host) | Device version | Cost |
|---|---|---|---|
| IMPACT | audio energy onset (flat, fast decay) and IMU impulse within 80 ms; either alone gives lower confidence | high-pass + 4 ms block energy vs slow background; IMU magnitude threshold | 0.1 MIPS, device |
| STALL | commanded speed vs wheel speed for 0.4 s; audio pitch drop and broadband rise raise confidence | already in the stall protection | trivial, device |
| STRAIN | pitch below the speed map by 12 % while the wheels turn | 8-24 Goertzel bins at 4 blocks/s, map learned on the host and sent down | about 1.5 MIPS, host first |
| SLIP | gyro z vs wheel yaw rate | already the estimator's slip flag | trivial, device |
| STUCK / LIFTED | wheels follow the command, no gyro rotation or sonar closing for 1 s; tilt over 12 degrees = lifted, unloaded pitch adds confidence | the same with the tilt from the accel | trivial, device (feeds `feat/stuck-detect`) |
| LINE_CROSSING | 4 spot edge times -> angle atan(v dt/dy) | edge stamps and a 4-point fit | trivial, needs the colour stream stamped (firmware) |
| FLOOR_TYPE | speed-normalised 2.5-7.5 kHz level step over 2 s windows at steady speed | one Goertzel bin per window | host first |

FFT is host only. Goertzel cost is one multiply-add per sample per bin (8 bins at 16 kHz about 0.5 MIPS in Q15).

## Estimators (consumers of events)

- Odometry EKF: SLIP and LIFTED inflate wheel-odometry covariance or zero it; STALL/STUCK clamp velocity to zero; a LINE_CROSSING with a known line gives an absolute heading measurement (angle to the line normal), crossing time pins position along the track.
- SLAM v3 (`feat/slam-sim`): IMPACT and STALL with the pose give a contact point `pose + 0.07 m` forward (wall hit not seen by sonar); sonar range-rate vs wheel speed rejects range outliers; FLOOR_TYPE marks map regions.
- Stuck detector (`feat/stuck-detect`): consumes the same inputs; the host events are the reference and calibration data for its thresholds.
- Place fingerprints (not implemented): Wi-Fi RSSI of visible APs (the radio already scans), ambient light from the colour sensor with its LED off, and room acoustics (reverb tail of the robot's own chirp; the speaker and mic sit on the same board) as a vector per pose for loop-closure candidates.

## Prioritized roadmap

1. Bench recordings with the current firmware (steps 1-4 above, USB audio for the stand): calibrates the pitch map and thresholds, tells whether the mic carries enough signal over motor noise.
2. Firmware: stamped mic stream on port 7449 (above), then a stamped 100-200 Hz colour edge stream and native 200 Hz IMU over a new private message (vibration band to 40 Hz).
3. Move IMPACT, STUCK, LIFTED, LINE_CROSSING to the device (cheap rules) with the host analysis as reference; send events as an `OPENMBOT_EVENT` message.
4. Pitch tracker on the device (Goertzel bank) only if the host-side STRAIN proves useful.
5. Feed events into the EKF and SLAM; place fingerprints last.

## Known limits

- Everything is validated on synthetic data only: pitch law (120 + 1100 v Hz), impulse shapes, floor spectra are assumptions, not measurements.
- Colour byte meaning and the spot spacing are unmeasured; `DEFAULT_SPOT_Y_M` is a placeholder and the colour data currently stream at most 10 Hz on change, so line crossings cannot be extracted from real data until the stamped stream exists.
- Motor controller PWM may be above the 8 kHz audio Nyquist; only the gear/commutation whine is expected in band. The bench run decides whether pitch tracking is feasible at all.
- The wheel-speed to ground-speed mapping is taken from the encoders; on a stand it is only the wheel.
