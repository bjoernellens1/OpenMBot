# Timing: device timestamps and host clock sync

Every sensor sample carries the ESP32 clock at **acquisition**, so recordings and live streams can be aligned
on one timeline.

## Time base

One monotonic device clock everywhere: `esp_timer_get_time()` (64-bit microseconds since boot, ~1 us
resolution, about 1 us per call, never read inside a critical section). The estimator, history, MAVLink
(`time_usec` / `time_boot_ms`) and Link stamps all use it. `receipt_us` (when the task *read* the bytes) is kept
beside it for freshness checks and estimator pairing; consumers that want the measurement time use `stamp_us`.
Helpers are pure integer C: `firmware/core/stamp.h`, `firmware/core/drivers/imu_clock.h` (host-compiled by
`tests/test_timestamps.py`, `scripts/timestamps_bench.py`; no allocation, printf or float in the stamping paths).

## Per-sensor stamp and expected error

| Sensor | Stamp | Expected error |
|---|---|---|
| Shield encoders, battery (mBuild request/reply) | midpoint between the request send time and the back-dated first reply byte; `rtt_us` (request to first reply byte) recorded per sample | bounded by +-rtt/2 (about 1-3 ms at the 20 ms poll; the module samples somewhere inside the round trip) plus tens of microseconds of back-dating error |
| Ultrasonic, push mode | back-dated first byte minus half the echo flight time (`range_mm * 2.915 us`) | tens of us for the UART part; the module's internal processing delay is unknown (`STAMP_ULTRASONIC_PROCESSING_US` in `stamp.h`, 0 until calibrated) |
| Ultrasonic, polled | request/reply midpoint like the encoders; the module needs tens to hundreds of ms to measure, so the bound is +-rtt/2 (large) | tens of ms; push mode is the precise one |
| Quad colour | back-dated first byte of the frame (`quad_color_t.stamp_us`, not on Link/MAVLink) | tens of us plus module delay |
| IMU (FIFO) | per-sample time, see below; newest sample in `imu.sample_us`, period in `imu.period_ns` | after about 20 s of convergence typically under 0.1 ms (host simulation with 1.5 % chip clock drift: max 0.1 ms, mean 5-50 us) |

### mBuild UART back-dating
After `uart_read_bytes()` returns, `now = esp_timer_get_time()` is taken and `uart_get_buffered_data_len()` queried
at the same moment. The first byte of a frame arrived
`(frame bytes + bytes after it in the chunk + bytes still buffered) * 10.851 us` earlier (10 bits at 921600
baud). The result never precedes the request. The UART driver now interrupts at 2 bytes in the FIFO
(`uart_set_rx_full_threshold(2)`) and after 2 idle symbols (`uart_set_rx_timeout(2)`), so bytes reach the task
within about two byte times instead of waiting for the default thresholds. Residual error is the wake-up
latency of the acquisition task after the last byte (task pinned, priority 5), normally tens of microseconds.
It is the dominant error only for replies that complete while the task is busy elsewhere (then the backlog
term corrects most of it).

### IMU FIFO reconstruction
The task reads the FIFO every 20 ms (several samples per batch); the batch arrival time is not the sample
time. Per batch the task records the time of the `FIFO_COUNT` read (midpoint of that I2C transfer) as an upper
bound for the newest sample, minus `remaining * period` when more samples stay in the FIFO. `imu_clock.h`
dead-reckons `newest = previous newest + n * period` and clamps it into `(bound - period, bound]`. The phase
therefore settles at the minimum observed age (well under 1 ms), and the clamp pressure measures the chip's
real output data rate: every 2 s the effective period (time delta / sample delta) updates `period_ns` through a
low-pass (fast for the first 12 windows), limited to +-5 % of the nominal 5 ms. This removes the IMU oscillator
drift against the ESP32 clock. Sample `k` back from the newest is `sample_us - k * period_ns / 1000`.
A FIFO overflow, misalignment or I2C error re-anchors (`imu_clock_gap`). The on-chip DLPF delays the signal;
its group delay (`imu_dlpf_delay_us[]`, 4.8 ms for the configured DLPF setting 3 / 42 Hz) is subtracted so the
stamp refers to when the motion happened. In direct mode (100 Hz fallback) the stamp is the start of the
register read plus half the transfer time.
The CyberPi IMU interrupt pin is not documented as wired to an ESP32 GPIO in the available notes, so no
data-ready ISR is used; if a pin is confirmed, an ISR that only stores `esp_timer_get_time()` would anchor each
batch to about 1 us and could replace the clamp.
`native_core.health()` reports `imu_odr_hz_est` and `imu_stamp_jitter_us` (slow mean phase correction per batch).
MAVLink `SCALED_IMU` / `ATTITUDE` `time_boot_ms` use `sample_us`.

## Exposing device time on Link (compatible)

- HELLO capability bit `0x10` (`STAMPED_CAPABILITY`): the firmware supports the items below. Old clients ignore
  the bit; old firmware lacks it and clients fall back to host receipt.
- `READ_STATE` selector with bit `0x80` set (`0x81` battery, `0x82` encoders, `0x84` sonar): the legacy reply
  followed by u64 LE acquisition stamps in device microseconds (battery +8, encoders +16 for left then right,
  sonar +8; 0 when the channel is invalid). Legacy selectors and replies are unchanged.
- `CLOCK` (op 10, empty request): reply `rx_us` (u64, device time when the frame was decoded) and `tx_us`
  (u64, just before the reply is framed).
- MAVLink `TIMESYNC` is answered by the robot (`tc1` = device ns); `scripts/mavlink_monitor.py` sends one request per
  second and prints/records `offset` (robot minus host) and RTT using the minimum-RTT sample of a window
  (`--no-timesync` disables it).

## Host clock sync

`openmbot/clock_sync.py` (`ClockSync`): NTP-style samples from CLOCK exchanges `offset = ((t1 - t0) + (t2 - t3)) / 2`,
`rtt = (t3 - t0) - (t2 - t1)`; over a sliding window of 64 only the lowest-RTT quarter is kept and a least-squares
line (offset + drift in ppm, drift held at 0 until a 2 s baseline exists) is fitted. `residual_s` is the RMS of
the kept samples around the line. Error is bounded by half the path asymmetry of the best samples: sub-millisecond
on a quiet link, about 1-2 ms on jittery Wi-Fi (synthetic test: 1.5 ms with 2-8 ms exponential jitter and 40 ppm drift).
`NativeRobot.read_sensors()` syncs on its first call (8 exchanges), then one exchange per second, requests the stamped
selectors and returns `SensorSample(..., clock_domain="device_synced")`:

- `timestamp_s`: the newest encoder stamp (else the range stamp) converted to the host clock (the `clock` given to
  `NativeRobot`, default `time.monotonic`). `device_time_us` and `range_device_time_us` hold the raw device times.
- Peers without the capability keep `clock_domain="host_receipt"` and `timestamp_s` = host receipt time as before.

## Using it

- Live: `robot = NativeRobot.connect_tcp(...)`; `sample = robot.read_sensors()`; `robot.clock_sync` exposes
  `offset_s`, `drift_ppm`, `residual_s`, `device_to_host(us)`.
- Dashboard (`scripts/dashboard.py`) and the ROS bridge (`ros/openmbot_ros robot_bridge`) back-date their message
  stamps by the sample's age on the host monotonic clock when the sample is `device_synced`; otherwise they use
  the receipt time as before.
- History export: device `t_us` is on the esp_timer clock. `python -m scripts.history_export ... --offset-us N`
  (or `history.to_csv(h, dir, offset_us)`, `to_mcap(h, path, offset_us)`) adds a host-clock offset
  (`host_us = device_us + offset_us`), e.g. `-ClockSync.offset_s * 1e6` from a sync done around the recording.
- Benchmark: `python -m scripts.timestamps_bench` (host C: about 1 ns per frame stamp and per IMU batch; on the
  device it is dominated by the 1 us `esp_timer_get_time()` call, a few calls per frame/batch).

## Known limits

- Estimation pairing and history keep using `receipt_us`/their own grid; switching them to `stamp_us` is a separate
  behaviour change.
- Module-internal processing delays (shield, ultrasonic) are not calibrated; the midpoint rule assumes the sample is
  taken halfway through the round trip.
- TCP/Wi-Fi CLOCK exchanges carry stack latency of the Link task on the robot; the min-RTT filter removes most of it.

## Latency

Two polls were replaced by event wakeups (firmware/core):

- The estimator (`core_est`) waits on a task notification given by the acquisition task after each encoder
  completion is published, with a 15 ms timeout as the fallback (it used to poll every 10 ms). Pairing and the
  usable checks are unchanged.
- The Link transport (`core_link`) is notified from the UART0 RX ISR and waits with a 20 ms timeout fallback
  (it used to `vTaskDelay(1)`). It still yields one tick when the per-pass RX budget is exhausted.

`native_core.health()` reports (always on, 32-bit, since boot): `tick_rate_hz`, `est_pair_age_us_max` and
`est_pair_age_us_mean` (publish time minus the older encoder receipt of the pair), `est_imu_age_us_max` (estimator
read time minus the IMU sample time), `est_wakeups`, `link_wakeups` (notified wakes). With
`CONFIG_FREERTOS_GENERATE_RUN_TIME_STATS`, `task_cpu_us` maps `core_est`, `core_acquire`, `core_imu`, `board_io`,
`mavlink`, `link_tcp`, `core_link`, `core_control`, `core_record`, `mp_task`, `IDLE0`, `IDLE1` to run time in us.

## Dashboard pose and transport profiling

Run the dashboard with `--debug-log FILE` and use `python3 scripts/pose_profile.py FILE --seconds 25`. The report separates intervals on the device clock, host receipt intervals, TIMESYNC round trips, and sampled pose age at the host when clock sync is available. The host can receive packets in bursts, so a receipt interval is different from single-packet latency. The moving-setpoint interval is host send cadence. Measuring command-to-motor latency requires a device-side timestamp as well.

One stationary CyberPi check used the quaternion image with the chassis off on USB. The dashboard recorded two 25-second windows. A bounded keep-awake request raised the reported power level from Idle to Active.

| Window | Native pose packets received per second | Device interval p99 / max | Host receive interval p99 / max | TIMESYNC RTT p95 |
| --- | ---: | ---: | ---: | ---: |
| Idle | 23.20 | 60.7 / 861 ms | 143.5 / 859 ms | 115.1 ms |
| Active | 23.88 | 58.1 / 62 ms | 133.3 / 188 ms | 90.0 ms |

This capture establishes the timing split in this bench condition. The long Idle gap also appears in device timestamps, and host arrival remains bursty in both windows. The captured hardware summary did not include Wi-Fi modem settings, and there were no motor commands in these windows. Repeat with an attended drive to measure moving control and distinguish power-state effects from run-to-run variation.

The longer stationary trace contained three pose gaps of roughly 0.86 seconds, spaced 120.6–120.7 seconds apart. IMU and attitude messages still arrived during those gaps. The spacing matched the optional FIFO reconfiguration schedule while the IMU was in direct-read fallback.

After deferring planned FIFO retries during healthy direct reads with an active MAVLink peer, the rebuilt image was installed and confirmed by Wi-Fi OTA. With the robot stopped, chassis off, and the same dashboard receiving, the next 255-second trace delivered 6,137 pose packets at 24.07 Hz. The device interval p99 was 59.54 ms and its maximum was 94.94 ms. The host receive interval p99 was 120.0 ms and its maximum was 249.3 ms. Estimated pose age at the host was 48.4 ms median and 111.7 ms p95. This capture spans two of the former retry periods. Network and host receive variation remains, and moving setpoint and command-to-motor latency still require an attended drive.

## Host mapping and ESP32 estimator benchmarks

Fast Anything 3.0.0 compared the complete synthetic workloads interleaved with an unchanged control. The SLAM replay used 1,800 sonar samples across five seeds and compared sampled poses, uncertainty, final weights and map contents. The sparse-map replay used 64 sweeps with translated viewpoints, echoes and missing returns. Both runs compared exact output digests.

| Workload | Median before | Median after | 95% speedup interval |
| --- | ---: | ---: | ---: |
| Host SLAM scan scoring and particle map reads | 796 ms | 721 ms | 1.055–1.116× |
| Host sparse sonar map integration | 813 ms | 685 ms | 1.160–1.222× |

Targeted direct comparisons also matched 120 scan-score inputs, 120 particle-grid reads, and the encoded maps and deltas from 2,000 sonar observations. The synthetic MAVLink receiver measurement attributed 1.2% of profile self time to its receive method, so this pass kept the packet and control paths intact.

In the ESP32 attitude loop, an unused accelerometer-only roll and pitch projection was removed. The fused pose and accelerometer weighting still use the same FP32 math. With ESP-IDF 5.5.6 at the CyberPi build's size-optimization setting, a QEMU ESP32 benchmark ran 4,096 steps in each scenario with five alternating baseline and candidate repetitions. Fused quaternion, angles and weight produced matching checksums for every run. The median emulated counter fell by 14.8% at rest, 12.1% with bumps and heading alignment, and 8.7% in gyro-only rotation. These are emulated counter measurements. Physical computation time and end-to-end teleop latency require separate measurements.
