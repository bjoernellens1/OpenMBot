# Native Core acquisition witness

The USB-only Core starts native acquisition on CPU 0 before starting MicroPython on CPU 1. The service owns UART2 on GPIO15/21 at the mBot2 shield's 921600 baud. ESP-IDF installs the UART interrupt from CPU 0. USB Link stays at 115200 baud. QEMU attaches the virtual shield to an unpaced socket.

`native_core.battery()` returns `(millivolts, receipt_us, sequence, validity)`. The source is the starter shield's battery voltage command (`power_get_battery_voltage`, command 0x71, a seven-bit-packed binary32 in volts). The value is the pack voltage rounded to integer millivolts; replies outside 2.0 to 5.5 V are rejected. The shield's own percentage command (0x79) is not used because it reads 48% on a full pack. The timestamp is the CyberPi's monotonic receipt time because the shield supplies no acquisition clock. The sequence advances only on a valid reply. Before the first valid reply the reading is unavailable. A failed poll, or a cached value older than one second, leaves the previous receipt and sequence intact and reports stale with no value. A valid zero stays distinct. Link keeps its existing integer percentage and millisecond tick representation. The percentage is derived from the voltage, linear from 3.3 V (0%) to 4.2 V (100%) and clamped.

`native_core.health()` reads low-rate cumulative metrics. The profile includes ESP timer-backed task CPU and idle counters, observed receive buffer high-water, exhausted receive budgets, attempts, misses, transaction time, release lateness and stack/heap minima. Task CPU and idle counters are 32-bit microsecond accumulators. Difference successive readings modulo 2³² and keep each interval below the wrap period. This profile disables tickless idle and the witness keeps the guest awake. Sleep residency and whole-board utilization require separate measurements. The UART driver uses a bounded ring. Hardware FIFO drop counts require a separate measurement.

## Build and run

Use the [public QEMU recipe](../../docs/PUBLIC-QEMU-IMAGE.md) with these changes:

1. Check out MicroPython tag `v1.29.0` at commit `0fd6c573ea815774668bbb16b8e197c8822368b2` and apply [the Core patch](micropython-v1.29.0-qemu-core.patch) followed by [the UART0 ownership patch](micropython-v1.29.0-native-link.patch). Copy [the LittleFS partition CSV](partitions-openmbot.csv) into the ESP32 port as `partitions-openmbot-qemu.csv` and apply the 8 MiB and custom table settings to `boards/sdkconfig.spiram_esp32`. Append `CONFIG_ESP32_REV_MIN_0=y` and `CONFIG_FREERTOS_USE_TICKLESS_IDLE=n`. Keep the upstream SPIRAM cache workaround.
2. Use the ESP-IDF 5.5.6 container below. Keep 5.5.4 as the fallback. Mount a writable cache at `/opt/esp/root_managed_components` if building as your user. After building `mpy-cross`, set `MICROPY_MPYCROSS` to its absolute path inside the container before building the ESP32 port. This keeps mpy-cross out of the ESP32 build directory if you pass `BUILD=`.
3. Mount the OpenMBot checkout into the container. Pass an absolute `USER_C_MODULES` path to a CMake file that includes `firmware/core/micropython.cmake` and, for the QEMU scheduler-hold check, `firmware/feasibility/esp_timer_latch/micropython.cmake`. C1 uses the existing timer fixture for the scheduler-hold witness.
4. Assemble the 8 MiB image with its own bootloader, partition table, initial OTA data and slot A application. Leave the shared LittleFS volume erased for first-boot provisioning. Skip the FAT creation step in the public QEMU recipe. Install `littlefs-python` for host staging on disposable LittleFS copies. For the optional profiling build, use a separate build directory and enable `CONFIG_FREERTOS_GENERATE_RUN_TIME_STATS` with `CONFIG_FREERTOS_RUN_TIME_STATS_USING_ESP_TIMER`.

| ESP-IDF | Docker Hub manifest digest |
| --- | --- |
| 5.5.6 | `docker.io/espressif/idf@sha256:bf72fe7a15c22849a9a94147301165a545fb8905d97c176cf748e3e4614cac84` |
| 5.5.4 | `docker.io/espressif/idf@sha256:b9f2d6ea1c19e0c9f7959bdb74a9e3c775642f9d0f3b841937c5fa3363db892b` |

Run with Espressif QEMU from the checkout.

```sh
python -m scripts.qemu_mbuild_smoke --qemu /path/to/qemu-system-xtensa \
    --flash /path/to/flash.bin --native-core
```

The witness checks telemetry via native Link, 10,000 correlated pings, 20 new sessions, UART2 ownership, Python compute and GC, a held MicroPython scheduler, and progress through failed startup and soft reset. It exercises unpowered devices, corrupt and missing replies, in-deadline and late UART2 fragments, encoder-port isolation, the receive budget, valid battery zero and sonar no-echo recovery. The optional profile counts matching partial replies whose deadline expired. It runs on a disposable flash copy. UART2 replies have no transaction identifier. The native task is non-blocking and pipelined without flushing in the steady state, and rejects reads after the deadline. Each wheel reply must echo the requested port. After a missed query, the scheduler waits 80 ms before retrying that address, command and port. Other devices remain eligible. Physical validation must bound delayed identical replies beyond that guard.

## C1 QEMU evidence

On Espressif QEMU 9.2.2, the ESP-IDF 5.5.6 profile passed 10,000 tagged Link pings, 20 reconnects and 228 UART2 polls. The cache advanced during both 800 ms VM workloads and during two scheduler holds. The witness verified stale reporting on a corrupt reply and silence, distinguished a valid zero, and kept the sequence running across soft reset with a failing startup. The profile observed the task on CPU 0 and MicroPython on CPU 1. Its two reply deadline misses came from the injected faults. The longest observed transaction was 90.09 ms, including the final UART wait tick. The minimum free acquisition stack was 2,324 bytes and the minimum free internal heap was 237,068 bytes.

The 5.5.6 application used 626,640 bytes with profiling and 624,640 bytes without it, including the scheduler-hold fixture in both builds. A paired test alternated build order across three runs per build on the same host CPU set. Each run performed 256 timed Link pings and the same workload and recovery checks. Median per-run p50/p95/p99/max wall RTT in milliseconds was 9.992/10.593/10.877/11.098 with profiling and 9.995/10.670/11.017/11.169 without it. These QEMU timings establish a functional regression baseline. Profiling overhead on revision 1.0 remains a physical bench gate.

The 623,920-byte ESP-IDF 5.5.4 build also passed the workload and recovery checks with 128 pings and 20 reconnects. Both builds retain the SPIRAM cache workaround, the two 3 MiB application slots and the 1,984 KiB shared FAT volume. The 5.5.6 build is the C1 candidate. The earlier 623,808-byte MicroPython 1.28.0 / ESP-IDF 5.4.2 witness remains available as the v0.1 reference.

## C2 scheduled acquisition

The QEMU configuration schedules a battery poll every 500 ms, each encoder every 40 ms, and sonar every 100 ms. The encoder deadline is 18 ms. Battery and sonar have 25 ms deadlines. One outstanding transaction uses UART2. The task selects the earliest due device and skips missed periods to avoid a catch-up burst. The reply completion time, sequence and validity belong to the individual device. Cached values expire after twice the scheduled period.

`native_core.encoders()` returns left and right snapshots from one cache copy. Its values are forward-positive wheel angles in radians. `native_core.sonar()` returns a snapshot in metres. Both extend the four battery fields with the integer used by legacy Link. The source and identity conversion follow the fixture's shield port and sonar address. The encoder wire snapshot keeps the signed integer degrees exactly. A valid no-echo increments the sonar sequence and reports unavailable. An expired or missed observation preserves the previous receipt but makes the value stale. Cold devices with no received sample report unavailable. The SDK keeps using its host receipt clock.

The pinned QEMU device inventory has generic I²C devices and no compatible CyberPi IMU model. IMU publication remains unavailable in this profile. Sampling the physical IMU and calibrating axes and bias require the dedicated board qualification.

## C3 native Link and maintenance

The UART0 interrupt feeds the native Link ring in managed mode. The transport task on CPU 0 has lower priority than acquisition and processes bounded batches. It reads cached acquisition state, keeps the v1 COBS/CRC/session/sequence format, and reports queue occupancy and drops in `native_core.health()`. The UART0 ISR stays on CPU 1 because MicroPython initializes it there. The STATUS GC field is the latest snapshot published by the VM at startup or after the user startup script returns.

A successful `MAINTENANCE` reply hands subsequent bytes to the upstream MicroPython REPL. Keep the console in maintenance during ordinary mpremote soft resets. Use `mpremote reset` for a hard reset that restores native Link and requires a fresh `HELLO`. Native Link owns UART0 on normal boot and the witness boots a clean shared filesystem. The v0.1 Python Link program remains the legacy fixture.

With upstream mpremote installed, verify handover, upload and restart:

```sh
python -m scripts.qemu_maintenance_smoke --qemu /path/to/qemu-system-xtensa \
    --flash /path/to/flash.bin --mpremote /path/to/mpremote --native-core
```

Pass `--mpy-cross` to exercise portable bytecode with the upstream tool from the same MicroPython source. The witness interrupts a busy Python startup through Link maintenance, repairs it and verifies the workload file survived reboot. [Matched build evidence](https://github.com/bjoernellens1/OpenMBot/pull/100)

For A/B recovery, follow the [update witness](../../docs/ARCHITECTURE.md#emulated-update-and-rollback). The runner enters Link maintenance to stage, inspect and confirm the candidate. [LittleFS and hardware-rate QEMU evidence](https://github.com/bjoernellens1/OpenMBot/pull/122)

### C3 QEMU evidence

On ESP-IDF 5.5.6, the 630,432-byte application passed 10,000 tagged Link pings, 20 reconnects, and signed encoder and sonar parity. An overlong stream saturated the 255-byte usable RX ring. The witness observed 259 dropped bytes, zero TX drops, and a valid reply after resynchronization. The installed SDK path preserved the host receipt clock on both connections. The 627,744-byte ESP-IDF 5.5.4 build passed the native smoke with 128 pings and 20 reconnects.

The `--native-core` and Python fixture `--link` witnesses send the same eight sonar payloads through UART2. The cases cover binary32 rounding on both sides of ties, valid range boundaries, a below-minimum echo and the no-echo sentinel. The fixture and native paths return the same millimetres and validity after each reply has entered its respective acquisition path.

The mpremote witness verified the uploaded file and observed ten native Link responses during a 2.25-second Python compute and GC workload after hard reset. The retired session stayed quiet and Ctrl-C worked in maintenance. The final 5.5.6 binary passed bad-digest rejection, an interrupted write after three blocks, full readback, rollback, confirmed boot, and FAT persistence.

## C4 managed motion in QEMU

The opt-in motion profile builds one authority that accepts the existing emulated Link commands and the MicroPython `native_motion` binding. The binding uses metres per second, radians per second and seconds. A caller must arm explicitly and can hold one finite lease of at most 500 ms. A second command cannot extend an active lease. STOP, a new Link session, maintenance and VM reset clear the setpoint and release ownership. The processor starts disarmed. The default Core profile exposes read-only telemetry.

The 10 ms control task monitors the latest encoder receipts. Loss of either fresh wheel sample disarms the authority. For simulated wheel targets of at least 40 mm/s, the stall check requires forward progress in the commanded direction within 220 ms. The axle track and thresholds apply to the simulator. The task exports an emulated setpoint, lease and generation in memory. UART2 continues to issue sensor reads. The host shield model accepts a generation once and expires it on its own clock. The witness verifies expiry with the guest paused, with the stop delivery cut, and when the host stops issuing commands on an open Link connection. It also checks signed movement, explicit stop, stale replay rejection and fresh-encoder stall.

Apply [the VM reset hook](micropython-v1.29.0-motion-reset.patch) after the Link patch. For this profile set `OPENMBOT_SIM_MOTION=1` inside the build environment and pass `firmware/core/micropython.cmake` as `USER_C_MODULES`. Append `CONFIG_ESP_TASK_WDT_PANIC=y` and `CONFIG_ESP_TASK_WDT_TIMEOUT_S=2` to the QEMU configuration. Assemble the disposable image and run:

```sh
python -m scripts.qemu_managed_motion --qemu /path/to/qemu-system-xtensa \
    --flash /path/to/flash.bin --elf /path/to/micropython.elf
```

ESP-IDF enables the interrupt watchdog on both cores with an 800 ms timeout. The control task subscribes to the task watchdog. The witness deliberately triggers both watchdogs in disarmed QEMU maintenance, checks each reset cause, and verifies a disarmed Link session after recovery. The 9 s RTC watchdog covers boot and releases ownership before the app starts. Keeping it active during application execution and sleep needs a separate supervised evaluation. Physical shield expiry and measured elevated-wheel stopping remain required for a hardware motion profile. [ESP-IDF watchdogs](https://docs.espressif.com/projects/esp-idf/en/release-v5.5/esp32/api-reference/system/wdts.html)

## Physical wheel output (H2 candidate)

Set `OPENMBOT_MOTION=1` (mutually exclusive with `OPENMBOT_SIM_MOTION`; CMake fails if both are set) and apply the motion-reset patch. The same authority, Link commands and `native_motion` binding then drive the real shield. The memory fixture stays simulator-only. HELLO advertises motion as in the simulator profile; host code must opt in with `NativeRobot.connect_usb(..., allow_motion=True)`.

- UART2 keeps one owner. The acquisition task writes motor frames between sensor reads: `car_spd_mode_apiece` (0x05, left rpm, right rpm, duration 150 ms, reserved 0, ramp 0) at most every 50 ms while a lease is fresh, and `car_stop` (0x09) twice on any disarm. It also sends one `car_stop` at startup. No speed frame is sent for an expired or disarmed lease. The shield is not waited on for replies.
- Frame encoding is in `mbuild_frames.c` and checked byte-for-byte by `tests/test_mbuild_motor_frames.py`.
- `car_spd_mode_apiece` takes body-frame wheel speeds and the shield mirrors port 2 itself (bench: a body-forward command on each wheel drove both forward only without host-side negation). Core reports the right encoder negated so forward is positive on both wheels.
- The current owner may renew an active lease (physical profile only), so continuous driving needs no re-arm; expiry, stop and disconnect still stop the wheels.
- The 150 ms shield duration is the shield-side expiry bridge between repeats. It is UNVERIFIED on hardware.
- Geometry is UNCALIBRATED nominal: wheel radius 32.5 mm, half track 56 mm. Wheel speed is clamped to 250 rpm (ratio preserved; free-spinning motors saturate near 265 rpm, measured). Link limits: 0.85 m/s, 4 rad/s. The stall check threshold is the 20 rpm equivalent (69 mm/s).
- Stop paths (all set a pending stop): lease expiry, explicit stop, new Link session, maintenance, watchdog failure, wheel stall, stale encoder, VM reset.
- Provenance: envelope and encoding from Makeblock neuron-engine (MIT); command IDs, rpm units and mirroring are from the owner's bench notes and await bench capture.

## C5 live odometry trial

Set `OPENMBOT_SIM_ODOMETRY=1` together with `OPENMBOT_SIM_MOTION=1` in the Core build environment to run the frozen float32 estimator on a single native task. It reads the existing UART2 encoder cache. Both samples must be fresh, from new sequences, and within 25 ms of one another. Each pair uses the newer receipt timestamp. The trial uses the virtual robot's 30 mm wheel radius and 120 mm track. The virtual peer supplies no gyro samples.

`native_odom.read()` returns one coherent snapshot in the local `odom` frame. `pose` is `(x_m, y_m, yaw_rad)`. `covariance` is a row-major 5 × 5 matrix ordered by x, y, yaw, forward speed and gyro bias. `time_us` and `wheel_sequences` identify the input pair. `wheel_age_us` measures the older receipt in that pair. `admitted_wheel_age_us` measures the older receipt in the last pair that corrected speed, or is `None` before the first accepted correction. `quality` is `unavailable`, `stale`, or `wheel_only`. The reader returns `None` before the first pair and publishes forward speed only while both wheels of the last accepted pair are at most 80 ms old. After a gap longer than 160 ms, the task keeps the pose mean and grows uncertainty without integrating the previous speed or yaw rate across the gap.

The managed-motion witness compares a straight segment and turn against the virtual robot's ground truth. It starts the virtual encoder counters near the signed 32-bit boundary, crosses it on both wheels during the straight segment and crosses back on the left wheel during the turn. It verifies coherent covariance, left-encoder loss while the right encoder progresses, recovery, and odometry progress during Python compute and garbage collection. It then injects encoder jumps and verifies that speed expires when the older accepted wheel passes 80 ms, even while the latest rejected pair is recent. Profiling builds report estimator CPU time and stack headroom. The task is pinned to CPU 0 with the control task. The default firmware keeps odometry disabled. Run the witness with `--odometry` on that image. The bench gate covers physical wheel calibration, IMU admission and end-to-end control deadlines.

## Continuous estimation (physical build)

`OPENMBOT_ESTIMATION` (default on with `OPENMBOT_MOTION`; `=0` disables; QEMU `OPENMBOT_SIM_*` profiles unchanged) starts `estimation.c` and the RAM recorder (`recording.c`, same 4,096 x 64-byte format as the C6 trial) on the hardware image. `core_est` integrates wheel odometry from the encoder cache at 25 Hz (nominal radius 32.5 mm, half track 56 mm, uncalibrated) and keeps 2,048 estimate records (64 bytes v2: `<Q5fI4f4f` wheel, flags, gyro-only, fused) in PSRAM, about 82 s. `native_core.odometry()` returns `None` or a dict with `pose`, `v`, `w`, `age_us`, `quality`, `wheel_only`, and `gyro_only` / `fused` (`(x, y, yaw, v, w)` tuples, `None` until the gyro contributed), `imu` stats and `stationary`. `native_core.odometry_history(cursor)` returns `(first_cursor, bytes)` pages of up to eight records. The estimate also feeds MAVLink ODOMETRY at 20 Hz ([docs/MAVLINK.md](../../docs/MAVLINK.md)). The tick path allocates nothing; critical sections only copy structs (guarded by `tests/test_estimation.py`). `imu.c` (`OPENMBOT_IMU`, on whenever estimation and board I/O are) reads the onboard IMU (0x69) as a third device on the board_io bus with on-chip DLPF, 200 Hz rate, +/-500 dps and an accel+gyro FIFO drained every 20 ms (direct-read fallback if the FIFO stays empty); the estimator adds gyro-only and fused poses, bias re-estimation only at true rest (wheels still, accel 1 g and steady, gyro quiet, > 1 s) and a slip flag. Details, assumptions (axis sign, FIFO order) and health keys: [docs/MAVLINK.md](../../docs/MAVLINK.md). MAVLink adds SCALED_IMU and ATTITUDE at 50 Hz.

History v2 (`history.c`, `history_codec.h`, built with `recording.c`) adds a delta-compressed RAM-only ring (default 1 MiB PSRAM, about 20 to 37 minutes) of encoders, IMU, sonar, battery, pose, wheel commands and motion state, exported with `native_core.history_blocks(cursor)`; format, rates and measurements: [docs/HISTORY.md](../../docs/HISTORY.md).

## C6 recording trial

Set `OPENMBOT_SIM_RECORDING=1` in the Core build environment to reserve a 256 KiB PSRAM ring. A low-priority native task samples the shared acquisition cache at 50 Hz. The 4,096 × 64-byte layout retains about 81.92 seconds before overwriting earlier records. A separate 32-record tail retains new stale transitions, skipped scheduler slots and Link drops. The allocator failure build adds `OPENMBOT_SIM_RECORDING_ALLOC_FAIL=1` to request more PSRAM than the largest available block.

Each little-endian v1 record contains the monotonic capture time and scheduler slot, four source sequence numbers, four last raw values and millisecond ages, two-bit validity per sensor, fault flags and the cumulative Link RX drop count. Sensor order is battery, left encoder, right encoder, and sonar. Units are millivolts, signed degrees, signed degrees, and millimetres. Validity is unavailable, fresh, stale, or no echo. A missing age is encoded as 65,535 and larger available ages saturate at 65,534. Interpret a raw value together with its validity. Storage and timestamps start again after a hard reset.

The host can read pages of up to eight records in Link maintenance while the sampler keeps running. Each page reports the first actual cursor so the host can count a retired prefix. A cursor overtaken midway through export causes an error. Pages copy at most 512 bytes while holding the recorder lock. Before handover, the witness keeps native Link active with tagged pings and range reads. It completes 33 sonar-loss and recovery cycles and injects an oversized UART0 frame to exercise recovery from receive overflow. The first wrapped sample and fault records must timestamp inside the Link window, and the wrapped sample must include a Link receive drop. After accepting a first page from a retired starting cursor, the witness pauses until the recorder overwrites the next requested page. The export must abort. The witness retries against a fresh cursor and replays the retained archive without a device.

```sh
python -m scripts.qemu_core_recording --qemu /path/to/qemu-system-xtensa \
    --flash /path/to/flash.bin --output capture.ombr
python -m scripts.core_recording capture.ombr
```

Add `--jsonl` to emit each retained sample and fault record with its source sequences, validity and age, followed by the replay summary.

Build with `OPENMBOT_SIM_RECORDING_TEST_DELAY=1` and pass `--expect-gap` to verify missed-slot accounting after a deliberate recorder task delay. For the allocator failure build, use `--allocation-failure` instead of `--output`. The witness verifies that Link still answers and the native sonar sequence advances after allocation failure. Both checks use disposable flash and a synthetic mBuild peer. On-device snapshots, persistence on FAT, board timing and concurrent logging under physical control remain separate qualification checks.

The normal ESP-IDF 5.5.6 QEMU trial recorded 4,151 samples by the export fence and reported a slow reader's 14 retired records. The host replayed 4,092 contiguous retained records spanning 81.82 simulated seconds and all 32 retained fault records after the tail wrapped. The ordinary run skipped zero scheduler slots. A forced recorder delay produced six skipped slots, and guest and replay counters agreed. Under forced PSRAM allocation failure, Link still answered and sonar acquisition advanced with the recorder disabled. With the recorder enabled, the existing native Link witness passed 10,000 tagged pings, 20 reconnects, and acquisition during VM compute, garbage collection and a scheduler hold.

## Driver layout

Hardware drivers live in `firmware/core/drivers/`. The CMake include path keeps existing `#include "mbuild.h"` lines working. The Wi-Fi patch follows the native-link and motion-reset patches in the build sequence.

## Wi-Fi Link (standard hardware build, LAN only)

The standard hardware build (Wi-Fi + physical motion + Link TCP) adds Wi-Fi and lwIP sockets and serves OpenMBot Link over TCP port 7447 ([protocol and safety rules](../../docs/LINK-TCP.md)). Bluetooth (except the opt-in gamepad build below), ESP-NOW, WebSocket and WebREPL stay off. The USB-only build is the named fallback (below). QEMU profiles (`OPENMBOT_SIM_*`, no Wi-Fi patch) are unchanged.

Apply `micropython-v1.29.0-wifi-link.patch` after the native-link and motion-reset patches. With the patch applied and no flags, the build is Wi-Fi + motion + Link TCP (the patch sets `OPENMBOT_MOTION`, `OPENMBOT_LINK_TCP` and `OPENMBOT_CONNECTED` itself; passing them explicitly is still accepted). Set `OPENMBOT_USB_ONLY=1` for the USB-only fallback (no Wi-Fi or sockets; `OPENMBOT_MOTION=1` may still be added for USB motion). `OPENMBOT_USB_ONLY` together with `OPENMBOT_CONNECTED` or `OPENMBOT_LINK_TCP` fails the configure step. Any `OPENMBOT_SIM_*` flag disables the default. The patch appends `boards/sdkconfig.openmbot-connected` (PPP off, Wi-Fi task and lwIP tcpip task pinned to CPU 1) to the SDK defaults.

Opt-in DualShock 4 teleoperation (`OPENMBOT_GAMEPAD=1`, Bluepad32 on BTstack, Bluetooth Classic) adds `micropython-v1.29.0-gamepad.patch` and `drivers/gamepad.c`; see [the gamepad guide](../../docs/GAMEPAD.md) for pairing, controls, safety and the build.

Wi-Fi Link plus `scripts/teleop.py` is the standard way to run the robot. Provision over USB with motion disarmed. Keep the password and key files outside the repository with mode 0600:

```sh
python scripts/provision_wifi.py --device /dev/ttyUSB0 --ssid MyLan \
    --password-file wifi.pass --key-file robot.key --generate-key
```

Install `main_wifi.py` as `/main.py` and optionally `setup_portal.py` as `/setup_portal.py` (for example `mpremote cp main_wifi.py :main.py` and `mpremote cp setup_portal.py :setup_portal.py`). Any failure leaves USB Link untouched. By default (`"mode": "auto"` in `/wifi.json`), `main_wifi.py` connects to the configured station with power saving off (`PM_NONE`, 15 s timeout) and starts Link TCP + MAVLink. If `/wifi.json` is missing or station connection fails, it automatically switches to a WPA2-PSK maintenance hotspot (`OpenMBot-XXXX`, `192.168.4.1`, max 2 clients) and starts the cooperative zero-thread maintenance webserver (`setup_portal.py`, polled by `status_display.py`), displaying the per-boot WPA2 passphrase and 8-character setup PIN on the CyberPi LCD (`DEBUG -> SETUP AP`). Supported `/wifi.json` `"mode"` values are `"auto"` (default STA-first with AP fallback), `"sta"` (station only), `"ap"` (hotspot only), and `"apsta"` (concurrent STA + AP; avoid with Bluetooth Classic enabled due to single-radio contention). The maintenance portal allows Wi-Fi initial setup/re-setup, `/link.key` provisioning, read-only diagnostics, safe motor-off POST, and reboot/reset actions — it exposes **no motor actuation**. Connect from the host:

```python
robot = NativeRobot.connect_tcp("192.168.1.50", key=open("robot.key", "rb").read())
```

Safety: one authenticated connection is active and a new one evicts the old one and disarms motion. USB and TCP motion owners are separate and any HELLO on either disarms. While armed, 250 ms without an authenticated record disarms the robot (`LINK_LOST`). Renew DRIVE at 10 to 20 Hz. MAINTENANCE is refused over TCP, so provisioning and firmware updates stay on USB.

Caveats: the Wi-Fi password and Link key are stored in plaintext on the robot's LittleFS, which is not flash-encrypted. TCP Link authenticates and protects integrity and ordering but does not encrypt. Use only on a trusted LAN and never expose port 7447 to the internet. Hardware and RF behaviour are not qualified by this profile.

## LED bar

`board_io.c` owns the CyberPi I2C bus (GPIO18/19) and runs a flicker-free hardware-dimming task for the LED bar (AW9523B DIM registers, writes only on change; priority 4, CPU1); `/led.py` is the application API. See [docs/LED.md](../../docs/LED.md).
