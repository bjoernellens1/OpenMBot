# Native Core acquisition witness

The USB-only QEMU candidate starts native acquisition on CPU 0 before starting MicroPython on CPU 1. The service exclusively owns UART2 on GPIO15/21 at the fixture's 115200 baud. ESP-IDF installs the UART interrupt from CPU 0. This baud rate applies to the virtual shield. The installed CyberPi's mBuild bus uses its own hardware settings.

`native_core.battery()` returns `(permille, receipt_us, sequence, validity)`. The source is the starter shield's battery command. Calibration is identity on the shield's reported percentage, converted to dimensionless parts per thousand. The timestamp is the CyberPi's monotonic receipt time because the shield supplies no acquisition clock. The sequence advances only on a valid reply. Before the first valid reply the reading is unavailable. A failed poll, or a cached value older than one second, leaves the previous receipt and sequence intact and reports stale with no value. A valid zero stays distinct. Link keeps its existing integer percentage and millisecond tick representation.

`native_core.health()` reads low-rate cumulative metrics. The profile includes ESP timer-backed per-core idle time, CPU time and free stack minima for the VM, acquisition, Link and enabled native control, recorder and odometry tasks. It also reports heap minima, observed receive buffer high-water, exhausted receive budgets, Link drops, attempts, misses, transaction time and release lateness. UART2 read wait covers elapsed time inside the UART driver's byte reads. Link dispatch measures decode through the reply write attempt. It excludes time before dispatch and transit to the host. Sensor ages in milliseconds and packed validity follow Link order (battery, left wheel, right wheel, sonar). An age of `None` means the sensor has supplied no usable reply.

`task_runtime_counter_bits` reports the configured FreeRTOS width for the idle and per-task CPU counters. Use 64-bit ESP timer counters for overnight profiling. With the 32-bit configuration, the microsecond clock rolls over after about 71 minutes. [ESP-IDF runtime counter settings](https://docs.espressif.com/projects/esp-idf/en/v5.5.6/esp32/api-reference/kconfig-reference.html#config-freertos-run-time-counter-type)

Accelerated QEMU runs on ESP-IDF 5.5.4 and 5.5.6 sampled `native_core.health()` and `esp32.idf_task_info()` over 80 minutes of guest uptime. Both APIs reported idle counters above 2³² µs. A separate 32-bit build preserved its counter width and reported a positive task-info total past the tagged small-integer limit, where the unpatched MicroPython control reported a negative total.

The FreeRTOS scheduler updates task CPU and idle counters on each context switch. Difference successive readings from the same boot modulo 2 to the power of `task_runtime_counter_bits` and keep each interval below the wrap period. The runtime can credit a task slice that began before the observation window. The standby report preserves raw idle deltas and leaves a core's busy percentage unavailable when its idle delta exceeds the interval.

With profiling enabled and automatic tickless sleep disabled, `native_core.health()` counts explicit light-sleep calls and accumulates their elapsed call windows in `light_sleep_calls` and `light_sleep_call_us`. `idle_sample_overlaps_sleep` marks a health observation collected across an in-progress call. The standby report computes awake utilization for windows with no overlapping or intervening calls. Call windows include sleep setup, exit and scheduling overhead. Physical sleep residency, FIFO drops and whole-board power require bench measurements. [ESP-IDF timer behavior during sleep](https://docs.espressif.com/projects/esp-idf/en/v5.5.6/esp32/api-reference/system/esp_timer.html#sleep-mode-considerations)

## Build and run

Use the [public QEMU recipe](../../docs/PUBLIC-QEMU-IMAGE.md) with these changes:

1. Check out MicroPython tag `v1.29.0` at commit `0fd6c573ea815774668bbb16b8e197c8822368b2` and apply [the Core patch](micropython-v1.29.0-qemu-core.patch) followed by [the UART0 ownership patch](micropython-v1.29.0-native-link.patch). Put the dedicated partition CSV in the same location and apply the 8 MiB and custom table settings to `boards/sdkconfig.spiram_esp32`. Append `CONFIG_ESP32_REV_MIN_0=y` and `CONFIG_FREERTOS_USE_TICKLESS_IDLE=n`. Keep the upstream SPIRAM cache workaround.
2. Build with the ESP-IDF 5.5.6 or 5.5.4 container from the table below. Mount a writable cache at `/opt/esp/root_managed_components` if building as your user. After building `mpy-cross`, set `MICROPY_MPYCROSS` to its absolute path inside the container before building the ESP32 port. This keeps mpy-cross out of the ESP32 build directory if you pass `BUILD=`.
3. Mount the OpenMBot checkout into the container. Pass an absolute `USER_C_MODULES` path to a CMake file that includes `firmware/core/micropython.cmake` and, for the QEMU scheduler-hold check, `firmware/feasibility/esp_timer_latch/micropython.cmake`. C1 uses the existing timer fixture for the scheduler-hold witness.
4. For the profiling build apply [the MicroPython runtime counter patch](micropython-v1.29.0-runtime-counter.patch) and add `CONFIG_FREERTOS_GENERATE_RUN_TIME_STATS=y`, `CONFIG_FREERTOS_RUN_TIME_STATS_USING_ESP_TIMER=y` and `CONFIG_FREERTOS_RUN_TIME_COUNTER_TYPE_U64=y`. The patch preserves the configured width in `esp32.idf_task_info()`. For the control, use a separate build directory and omit those three settings. Hold `CONFIG_FREERTOS_USE_TRACE_FACILITY=y` in both builds. For the estimator cycle comparison, build both with `CONFIG_PM_ENABLE=n` and keep the default CPU frequency fixed at 160 MHz. Assemble each 8 MiB image with its own bootloader and partition table and a prepared FAT volume.

| ESP-IDF | Docker Hub manifest digest |
| --- | --- |
| 5.5.6 | `docker.io/espressif/idf@sha256:bf72fe7a15c22849a9a94147301165a545fb8905d97c176cf748e3e4614cac84` |
| 5.5.4 | `docker.io/espressif/idf@sha256:b9f2d6ea1c19e0c9f7959bdb74a9e3c775642f9d0f3b841937c5fa3363db892b` |

Run with Espressif QEMU and `mcopy` from the checkout. The witness stages a deliberately failing startup file on the disposable FAT image before boot. This isolates the soft-reset and acquisition checks from concurrent flash erase/write behavior.

```sh
python -m scripts.qemu_mbuild_smoke --qemu /path/to/qemu-system-xtensa \
    --flash /path/to/flash.bin --native-core
```

The witness checks telemetry via native Link, 10,000 correlated pings, 20 new sessions, UART2 ownership, Python compute and GC, a held MicroPython scheduler, and progress through failed startup and soft reset. It exercises unpowered devices, corrupt and missing replies, valid battery zero, and sonar no-echo recovery. A left encoder reply arrives without its terminator. The fixture sends the missing terminator and a complete left reply while the right encoder query is active. The right encoder must keep updating, and the left must stay stale until a later query receives both fragments within its deadline. With profiling enabled, `partial_reply_deadline_misses` counts deadlines reached with an unfinished matching address and command and, for an encoder, the matching port.

The UART2 noise fixture accepts a battery frame ending on byte 256 and rejects an otherwise valid frame ending on byte 257. OpenMBot Link must continue answering pings and showing encoder updates while the battery reading is unavailable, then recover the battery reading on a clean poll. Profiling builds must also record receive budget exhaustion.

The witness runs on a disposable flash copy. UART2 replies have no transaction identifier. The native task discards pending bytes before a new request and rejects reads after the deadline. Each wheel reply must echo the requested port. After a missed query, the scheduler waits 80 ms before retrying that address, command and port. Other devices remain eligible. Physical validation must bound delayed identical replies beyond that guard.

## C1 QEMU evidence

On Espressif QEMU 9.2.2, the ESP-IDF 5.5.6 profile passed 10,000 tagged Link pings, 20 reconnects and 228 UART2 polls. The cache advanced during both 800 ms VM workloads and during two scheduler holds. The witness verified stale reporting on a corrupt reply and silence, distinguished a valid zero, and kept the sequence running across soft reset with a failing startup. The profile observed the task on CPU 0 and MicroPython on CPU 1. Its two reply deadline misses came from the injected faults. The longest observed transaction was 90.09 ms, including the final UART wait tick. The minimum free acquisition stack was 2,324 bytes and the minimum free internal heap was 237,068 bytes.

The 5.5.6 application used 626,640 bytes with profiling and 624,640 bytes without it, including the scheduler-hold fixture in both builds. A paired test alternated build order across three runs per build on the same host CPU set. Each run performed 256 timed Link pings and the same workload and recovery checks. Median per-run p50/p95/p99/max wall RTT in milliseconds was 9.992/10.593/10.877/11.098 with profiling and 9.995/10.670/11.017/11.169 without it. These QEMU timings establish a functional regression baseline. Profiling overhead on revision 1.0 remains a physical bench gate.

The 623,920-byte ESP-IDF 5.5.4 build also passed the workload and recovery checks with 128 pings and 20 reconnects. Both builds retain the SPIRAM cache workaround, the two 3 MiB application slots and the 1,984 KiB shared FAT volume. The 5.5.6 build is the C1 candidate. The earlier 623,808-byte MicroPython 1.28.0 / ESP-IDF 5.4.2 witness remains available as the v0.1 reference.

## C2 scheduled acquisition

The QEMU configuration schedules a battery poll every 500 ms, each encoder every 40 ms, and sonar every 100 ms. The encoder deadline is 18 ms. Battery and sonar have 25 ms deadlines. One outstanding transaction uses UART2. The task selects the earliest due device and skips missed periods to avoid a catch-up burst. The reply completion time, sequence and validity belong to the individual device. Cached values expire after twice the scheduled period.

`native_core.encoders()` returns left and right snapshots from one cache copy. Its values are forward-positive wheel angles in radians. `native_core.sonar()` returns a snapshot in metres. Both extend the four battery fields with the integer used by legacy Link. The source and identity conversion follow the fixture's shield port and sonar address. The encoder wire snapshot keeps the signed integer degrees exactly. A valid no-echo increments the sonar sequence and reports unavailable. An expired or missed observation preserves the previous receipt but makes the value stale. Cold devices with no received sample report unavailable. The SDK keeps using its host receipt clock.

The pinned QEMU device inventory has generic I²C devices. The IMU is exercised separately with a synthetic MPU6887 on ESP Emulator.

### Opt-in native IMU trial

Apply [the I²C ownership patch](micropython-v1.29.0-imu-i2c.patch) to the same MicroPython source and build with `OPENMBOT_SIM_IMU=1`. Use a separate build directory from the default profile because MicroPython caches module registrations. The pinned `core_imu` task owns I²C1 on GPIO18/19, expects address `0x69` and identity `0x2e`, and polls at 100 Hz independently of the VM and UART2 owner. It checks data-ready before publishing the acceleration and angular-velocity vectors. Transfers have a 10 ms budget. An I²C error expires the cached value and backs off before checking identity and configuring again. An idle data-ready bit leaves the prior sequence and receipt untouched, and the reading expires after 30 ms.

`native_imu.read()` reports `acceleration_mps2` and `gyro_rad_s` with the sensor frame, nominal fixture calibration, receipt in monotonic microseconds, sequence and status. An unavailable or stale value has no vectors. A ready zero vector is valid. The calibration applies to the fixture. The board trial still needs to confirm coherent burst reads, data-ready behavior, bias and the transform into the robot frame.

```sh
python -m scripts.espemu_imu_probe --emulator /path/to/esp-emu \
    --cosim-tools /path/to/esp-emulator/tools --flash /path/to/imu/flash.bin
```

The opt-in build advertises Link IMU support and reads the same cache as `native_imu.read()`. `NativeRobot.read_imu()` preserves the sensor frame, calibration, receipt and sequence. The witness checks wrong identity, signed and zero readings, data-ready expiry, I²C loss and recovery over native Link. In maintenance it checks parity with the MicroPython binding, I²C ownership and acquisition progress during compute, garbage collection and a held scheduler. Board calibration and admission to odometry remain separate gates. [Link IMU snapshot](../../docs/USB-LINK-SPIKE.md#opt-in-core-imu-snapshot)

## C3 native Link and maintenance

The UART0 interrupt feeds the native Link ring in managed mode. The transport task on CPU 0 has lower priority than acquisition and processes bounded batches. It reads cached acquisition state, keeps the v1 COBS/CRC/session/sequence format, and reports queue occupancy and drops in `native_core.health()`. The UART0 ISR stays on CPU 1 because MicroPython initializes it there. The STATUS GC field is the latest snapshot published by the VM at startup or after the user startup script returns.

A successful `MAINTENANCE` reply hands subsequent bytes to the upstream MicroPython REPL. Keep the console in maintenance during ordinary mpremote soft resets. Use `mpremote reset` for a hard reset that restores native Link and requires a fresh `HELLO`. Native Link owns UART0 on normal boot, so the C3 witness boots an unmodified FAT volume and the v0.1 Python Link program remains the legacy fixture.

If a running startup program prevents a prompt, wait for the framed `MAINTENANCE` acknowledgement, send Ctrl-C, then wait for the prompt. The native maintenance witness exercises that order with an uploaded Python program that loops in compute and GC. It records the interrupted workload's window through mpremote once the prompt is available. It then replaces the startup, hard-resets to a fresh Link session and verifies the repaired startup and the saved result.

With upstream mpremote installed, verify handover, upload and restart:

```sh
python -m scripts.qemu_maintenance_smoke --qemu /path/to/qemu-system-xtensa \
    --flash /path/to/flash.bin --mpremote /path/to/mpremote --native-core
```

For A/B recovery from the confirmed v0.1 image, use the public OTA recipe with `--native-link-candidate` and the C3 application as slot B. The witness enters Link maintenance before reading and confirming slot B through MicroPython.

### C3 QEMU evidence

On ESP-IDF 5.5.6, the 630,432-byte application passed 10,000 tagged Link pings, 20 reconnects, and signed encoder and sonar parity. An overlong stream saturated the 255-byte usable RX ring. The witness observed 259 dropped bytes, zero TX drops, and a valid reply after resynchronization. The installed SDK path preserved the host receipt clock on both connections. The 627,744-byte ESP-IDF 5.5.4 build passed the native smoke with 128 pings and 20 reconnects.

The `--native-core` and Python fixture `--link` witnesses send the same eight sonar payloads through UART2. The cases cover binary32 rounding on both sides of ties, valid range boundaries, a below-minimum echo and the no-echo sentinel. The fixture and native paths return the same millimetres and validity after each reply has entered its respective acquisition path.

The mpremote witness verified the uploaded file and observed ten native Link responses during a 2.25-second Python compute and GC workload after hard reset. The retired session stayed quiet and Ctrl-C worked in maintenance. The final 5.5.6 binary passed bad-digest rejection, an interrupted write after three blocks, full readback, rollback, confirmed boot, and FAT persistence.

### Matched read-only Core builds

Build MicroPython 1.29.0 in fresh directories with the same network-free Core patches, UART0 transport and timer fixture on both pinned ESP-IDF versions. Use the SPIRAM variant with the trace facility enabled and runtime statistics disabled. Leave the optional motion, recorder, IMU, standby and Connected flags unset. The read-only firmware advertises battery, encoder and sonar capabilities. Both images passed 10,000 tagged Link exchanges, 20 reconnects, and native acquisition through startup failure and soft reset in Espressif QEMU 9.2.2.

| ESP-IDF | Application | Bootloader | App slot free after 32 KiB reserve |
| --- | ---: | ---: | ---: |
| 5.5.6 | 628,960 B | 22,848 B | 2,484,000 B |
| 5.5.4 | 626,272 B | 22,720 B | 2,486,688 B |

The paired builds have identical partition table binaries with two 3 MiB app slots and 1,984 KiB of FAT. Both effective configurations enable rollback and the SPIRAM cache workaround. The SDK-pinned esptool and a separate esptool 5.7.0 `image-info` check found valid checksums and image hashes, an 8 MiB flash setting, and an ESP32 revision range of 0.0 through 3.99 in both bootloaders and apps. These checks cover image metadata. Board compatibility and physical recovery still need supervised qualification. The retained 623,808-byte MicroPython 1.28.0 application matched the previously recorded reference image at the slot A offset.

Add `--mpy-cross /path/to/1.29.0/mpy-cross` to the native maintenance witness to compile its workload to portable MicroPython bytecode. The witness uploads the `.mpy` through `mpremote`, checks its readback, and installs a small startup import. In the original timed workload, both SDK builds ran the same bytecode after hard reset, answered ten tagged Link requests during compute and GC, ignored the retired session, and restored Ctrl-C in maintenance.

A second clean 5.5.6 build reproduced the effective configuration, partition table, and executable code byte-for-byte. The app and bootloader binaries differed in their build timestamps, the application's embedded ELF hash, and the resulting image checksums and hashes. The native Link OTA witness started from confirmed 5.5.4 in slot A and installed 5.5.6 in slot B. It passed bad-digest rejection, boot after a three-block interruption, byte-for-byte readback, rollback before confirmation, persistent confirmed boot and FAT consistency in QEMU.

## C4 managed motion in QEMU

The opt-in motion profile builds one authority that accepts the existing emulated Link commands and the MicroPython `native_motion` binding. The binding uses metres per second, radians per second and seconds. A caller must arm explicitly and can hold one finite lease of at most 500 ms. A second command cannot extend an active lease. STOP, a new Link session, maintenance and VM reset clear the setpoint and release ownership. The processor starts disarmed. The default Core profile exposes read-only telemetry.

The 10 ms control task monitors the latest encoder receipts. Loss of either fresh wheel sample disarms the authority. For simulated wheel targets of at least 40 mm/s, the stall check requires forward progress in the commanded direction within 220 ms. The axle track and thresholds apply to the simulator. The task exports an emulated setpoint, lease and generation in memory. UART2 continues to issue sensor reads. The host shield model accepts a generation once and expires it on its own clock. The witness verifies expiry with the guest paused and with the stop delivery cut, alongside signed movement, explicit stop, stale replay rejection and fresh-encoder stall.

Apply [the VM reset hook](micropython-v1.29.0-motion-reset.patch) after the Link patch. For this profile set `OPENMBOT_SIM_MOTION=1` inside the build environment and pass `firmware/core/micropython.cmake` as `USER_C_MODULES`. Append `CONFIG_ESP_TASK_WDT_PANIC=y` and `CONFIG_ESP_TASK_WDT_TIMEOUT_S=2` to the QEMU configuration. Assemble the disposable image and run:

```sh
python -m scripts.qemu_managed_motion --qemu /path/to/qemu-system-xtensa \
    --flash /path/to/flash.bin --elf /path/to/micropython.elf
```

ESP-IDF enables the interrupt watchdog on both cores with an 800 ms timeout. The control task subscribes to the task watchdog. The witness deliberately triggers both watchdogs in disarmed QEMU maintenance, checks each reset cause, and verifies a disarmed Link session after recovery. The 9 s RTC watchdog covers boot and releases ownership before the app starts. Physical shield expiry and measured elevated-wheel stopping remain required for a hardware motion profile. [ESP-IDF watchdogs](https://docs.espressif.com/projects/esp-idf/en/release-v5.5/esp32/api-reference/system/wdts.html)

For the separate RTC watchdog witness, build `OPENMBOT_SIM_RTC_WDT=1` with `OPENMBOT_SIM_MOTION=1` in its own build directory. Use a disposable ESP Emulator image.

```sh
python -m scripts.core_rtc_watchdog --emulator /path/to/esp-emu \
    --flash /path/to/rtc-watchdog/flash.bin
```

The trial refuses the trigger in normal Link mode and arms a nominal 250 ms RTC watchdog only in disarmed maintenance. The tick interrupts and control task continue running. Recovery requires the ROM reason for an RTC watchdog digital system reset, retained RTC memory, disarm before Link startup and a new session that rejects the retired token. The guest verifies that boot released the watchdog. ESP Emulator v1.5.0 passed the trial on ESP-IDF 5.5.6 and 5.5.4. Espressif QEMU 9.2.2 left the RTC watchdog enable bit clear after the attempt. Application and sleep use on the physical board require supervised qualification. [ESP-IDF RTC watchdog setup](https://github.com/espressif/esp-idf/blob/v5.5.6/components/bootloader_support/src/bootloader_init.c#L83-L92) · [ESP32 reset reasons](https://github.com/espressif/esp-idf/blob/v5.5.6/components/soc/esp32/include/soc/reset_reasons.h#L40-L53)

With profiling enabled, `native_motion.timing()` provides the absolute difference from the configured 10 ms control period in 250 µs bins with one overflow bin at 8 ms. The witness reports the bin bounds for p50, p95 and p99 and the exact observed maximum, before the deliberate watchdog trips. Maximum decision time includes reading the wheel snapshot and waiting for shared locks. The existing missed-period counter counts intervals longer than two periods. With power management disabled, the pinned odometry task reports successful kernel calls, maximum elapsed cycles across the update and the configured frequency in `native_odom.read()`. Elapsed cycles can include interrupts or time when a higher-priority task runs on that CPU.

## C5 live odometry trial

The QEMU placement builds run the frozen float32 estimator on a single native task. It reads the existing UART2 encoder cache. Both samples must be fresh, from new sequences, and within 25 ms of one another. Each pair uses the newer receipt timestamp. The trial uses the virtual robot's 30 mm wheel radius and 120 mm track. The virtual peer supplies no gyro samples.

`native_odom.read()` returns one coherent snapshot in the local `odom` frame. `pose` is `(x_m, y_m, yaw_rad)`. `covariance` is a row-major 5 × 5 matrix ordered by x, y, yaw, forward speed and gyro bias. `time_us` and `wheel_sequences` identify the input pair. `wheel_age_us` measures the older receipt in that pair. `admitted_wheel_age_us` measures the older receipt in the last pair that corrected speed, or is `None` before the first accepted correction. `quality` is `unavailable`, `stale`, or `wheel_only`. The reader returns `None` before the first pair and publishes forward speed only while both wheels of the last accepted pair are at most 80 ms old. After a gap longer than 160 ms, the task keeps the pose mean and grows uncertainty without integrating the previous speed or yaw rate across the gap.

The managed-motion witness compares a straight segment and turn against the virtual robot's ground truth. It starts the virtual encoder counters near the signed 32-bit boundary, crosses it on both wheels during the straight segment and crosses back on the left wheel during the turn. It verifies coherent covariance, left-encoder loss while the right encoder progresses, recovery, and odometry progress during Python compute and garbage collection. It then injects encoder jumps and verifies that speed expires when the older accepted wheel passes 80 ms, even while the latest rejected pair is recent. Profiling builds report estimator CPU time and stack headroom. The default firmware keeps odometry disabled. The bench gate covers physical wheel calibration, IMU admission and end-to-end control deadlines.

In three ESP-IDF 5.5.6 QEMU runs, one per placement, the final position error stayed below 0.25 mm and yaw error below 0.004 rad for the simulated straight-and-turn fixture. The task retained at least 1,900 bytes of its 3,072-byte stack in these runs. The estimator build added 3,472 bytes to each application image. The unchanged float32 kernel also passed the frozen host accuracy replay and the 63,968-frame stress run.

## P2 task placement comparison

Build the same Core image with profiling, `OPENMBOT_SIM_MOTION=1` and `OPENMBOT_SIM_RECORDING=1`. Use separate build directories for the default image and each comparison. Set `OPENMBOT_SIM_PLACEMENT` to `S1`, `S2` or `S3` before configuring each comparison. All three builds keep the upstream VM on CPU 1 and the UART2 acquisition and Link transport tasks on CPU 0.

| Profile | Control and odometry CPU | Recorder CPU eligibility |
| --- | --- | --- |
| S1 | 0 | 0 |
| S2 | 1 | 0 |
| S3 | 1 | 0 or 1 |

Run the C4 witness with `--placement S1`, `--placement S2` or `--placement S3` and the matching flash and ELF. It checks the scheduler's task affinities and the two installed UART interrupt routes from disarmed maintenance. `-1` indicates a task that can run on either core. The C1–C3 native smoke and C6 recording witness also accept these flash images. Physical control, application headroom and timing under concurrent estimation and board loads remain required for placement selection.

All three ESP-IDF 5.5.6 builds used byte-identical SDK configurations and passed 10,000 tagged Link exchanges, 20 reconnects, and acquisition during Python compute and garbage collection in Espressif QEMU 9.2.2. Odometry published a new timestamp within each of the three scheduler holds in every placement. All builds passed the managed-motion witness with UART0 on CPU 1 and UART2 on CPU 0. S3 recovered 4,093 retained records and the full 32-record fault tail after wrap, with zero skipped capture slots. The default read-only image passed the updated Link witness with 128 tagged exchanges and 20 reconnects.

ESP-IDF 5.5.4 also passed the S3 managed-motion and odometry witness, 128 tagged exchanges and 20 reconnects. The 638,960-byte ESP-IDF 5.5.6 S3 image passed QEMU inactive-slot installation, including bad-digest rejection, a three-block interruption, complete readback, rollback, confirmed reboot and shared FAT consistency.

## C6 recording trial

Set `OPENMBOT_SIM_RECORDING=1` in the Core build environment to reserve a 256 KiB PSRAM ring. A low-priority native task samples the shared acquisition cache at 50 Hz. The 4,096 × 64-byte layout retains about 81.92 seconds before overwriting earlier records. A separate 32-record tail retains new stale transitions, skipped scheduler slots and Link drops. The allocator failure build adds `OPENMBOT_SIM_RECORDING_ALLOC_FAIL=1` to request more PSRAM than the largest available block.

Each little-endian v1 record contains the monotonic capture time and scheduler slot, four source sequence numbers, four last raw values and millisecond ages, two-bit validity per sensor, fault flags and the cumulative Link RX drop count. Sensor order is battery, left encoder, right encoder, and sonar. Units are parts per thousand, signed degrees, signed degrees, and millimetres. Validity is unavailable, fresh, stale, or no echo. A missing age is encoded as 65,535 and larger available ages saturate at 65,534. Interpret a raw value together with its validity. Storage and timestamps start again after a hard reset.

The host can read pages of up to eight records in Link maintenance while the sampler keeps running. Each page reports the first actual cursor so the host can count a retired prefix. A cursor overtaken midway through export causes an error. Pages copy at most 512 bytes while holding the recorder lock. Before handover, the witness keeps native Link active with tagged pings and range reads. It completes 33 sonar-loss and recovery cycles and injects an oversized UART0 frame to exercise recovery from receive overflow. The first wrapped sample and fault records must timestamp inside the Link window, and the wrapped sample must include a Link receive drop. After accepting a first page from a retired starting cursor, the witness pauses until the recorder overwrites the next requested page. The export must abort. The witness retries against a fresh cursor and replays the retained archive without a device.

```sh
python -m scripts.qemu_core_recording --qemu /path/to/qemu-system-xtensa \
    --flash /path/to/flash.bin --output capture.ombr
python -m scripts.core_recording capture.ombr
```

Add `--jsonl` to emit each retained sample and fault record with its source sequences, validity and age, followed by the replay summary.

Build with `OPENMBOT_SIM_RECORDING_TEST_DELAY=1` and pass `--expect-gap` to verify missed-slot accounting after a deliberate recorder task delay. For the allocator failure build, use `--allocation-failure` instead of `--output`. The witness verifies that Link still answers and the native sonar sequence advances after allocation failure. Both checks use disposable flash and a synthetic mBuild peer. Board timing and concurrent logging under physical control remain separate qualification checks.

The normal ESP-IDF 5.5.6 QEMU trial recorded 4,151 samples by the export fence and reported a slow reader's 14 retired records. The host replayed 4,092 contiguous retained records spanning 81.82 simulated seconds and all 32 retained fault records after the tail wrapped. The ordinary run skipped zero scheduler slots. A forced recorder delay produced six skipped slots, and guest and replay counters agreed. Under forced PSRAM allocation failure, Link still answered and sonar acquisition advanced with the recorder disabled. With the recorder enabled, the existing native Link witness passed 10,000 tagged pings, 20 reconnects, and acquisition during VM compute, garbage collection and a scheduler hold.

### Disarmed FAT snapshots

In disarmed Link maintenance, `native_recording.snapshot(limit)` returns a bounded OMBR v1 archive. `limit` is 1–128 recent samples. A snapshot also includes up to 32 retained faults and the gap count at the same capture fence. Each copy holds the recorder lock for at most 512 bytes. If either ring overwrites the requested range before the copy completes, the call raises an error. The largest archive is 10,288 bytes.

The [maintenance helper](save_recording.py) writes and synchronizes a sibling `.part` file before renaming it to the requested archive name and synchronizing the directory update. It refuses an existing archive and cleans up its own staging file on a reported write failure. The `.part` suffix is reserved. After an interrupted save, remove that save's `.part` file in disarmed maintenance before retrying the same name. Copy the helper to the guest during maintenance and call `save_recording.save('/capture.ombr', 128)` from the MicroPython REPL. Replay the file on the host with `python -m scripts.core_recording capture.ombr`.

Add `--snapshot-output snapshot.ombr` to the QEMU recording witness to test file creation, short-write cleanup and refusal to replace an existing file. It fills the disposable guest FAT volume and checks that `ENOSPC` leaves neither an archive nor a staging file. It frees the space and retries the same name. The witness also stops the emulator after syncing a 64-byte prefix, then checks the unpublished staging file and the previous archive after cold boot. It clears the orphan, retries the save, replays the archives and runs a FAT consistency check. The managed-motion placement witness checks snapshot refusal during an active emulated lease. Physical flash timing and power interruption during a FAT update require bench verification.

The snapshot report differences the recorder's sample, skipped-slot and fault counters across the full-ring export, guest setup, short-write cleanup, full-volume test, snapshot creation, FAT publication and verification before reboot. The archive header supplies the snapshot capture fence. The interval after that fence includes the archive copy and FAT publication. The witness checks that the snapshot preserves every fault still retained from the earlier ring export, and reports how many of those earlier faults have retired.

On ESP-IDF 5.5.6 and Espressif QEMU 9.2.2, S3 saved and replayed a 10,288-byte snapshot with 128 recent samples and the full 32-record fault tail. The snapshot matched after a cold boot, and the FAT check passed. The managed-motion witness refused a capture while armed. The forced allocation failure image refused snapshots while Link and acquisition continued. The forced-gap archive preserved all six missed slots in its cumulative count. The normal S3 build also passed 10,000 tagged Link exchanges and 20 reconnects.
