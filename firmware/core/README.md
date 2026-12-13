# C1 native battery witness

The USB-only C1 QEMU candidate starts a 2 Hz native battery service on CPU 0 before starting MicroPython on CPU 1. The service exclusively owns UART2 on GPIO15/21 at the fixture's 115200 baud. ESP-IDF installs the UART interrupt from CPU 0. This baud rate applies to the virtual shield. The installed CyberPi's mBuild bus uses its own hardware settings.

`native_core.battery()` returns `(permille, receipt_us, sequence, validity)`. The source is the starter shield's battery command. Calibration is identity on the shield's reported percentage, converted to dimensionless parts per thousand. The timestamp is the CyberPi's monotonic receipt time because the shield supplies no acquisition clock. The sequence advances only on a valid reply. Before the first valid reply the reading is unavailable. A failed poll, or a cached value older than one second, leaves the previous receipt and sequence intact and reports stale with no value. A valid zero stays distinct. Link keeps its existing integer percentage and millisecond tick representation.

`native_core.health()` reads low-rate cumulative metrics. The profile includes ESP timer-backed task CPU and idle counters, observed receive buffer high-water, exhausted receive budgets, attempts, misses, transaction time, release lateness and stack/heap minima. Task CPU and idle counters are 32-bit microsecond accumulators. Difference successive readings modulo 2³² and keep each interval below the wrap period. This profile disables tickless idle and the witness keeps the guest awake. Sleep residency and whole-board utilization require separate measurements. The UART driver uses a bounded ring. Hardware FIFO drop counts require a separate measurement.

## Build and run

Use the [public QEMU recipe](../../docs/PUBLIC-QEMU-IMAGE.md) with these changes:

1. Check out MicroPython tag `v1.29.0` at commit `0fd6c573ea815774668bbb16b8e197c8822368b2` and apply [the C1 patch](micropython-v1.29.0-qemu-core.patch). Put the dedicated partition CSV in the same location and apply the 8 MiB and custom table settings to `boards/sdkconfig.spiram_esp32`. Append `CONFIG_ESP32_REV_MIN_0=y` and `CONFIG_FREERTOS_USE_TICKLESS_IDLE=n`. Keep the upstream SPIRAM cache workaround.
2. Build with the ESP-IDF 5.5.6 or 5.5.4 container from the table below. Mount a writable cache at `/opt/esp/root_managed_components` if building as your user. After building `mpy-cross`, set `MICROPY_MPYCROSS` to its absolute path inside the container before building the ESP32 port. This keeps mpy-cross out of the ESP32 build directory if you pass `BUILD=`.
3. Mount the OpenMBot checkout into the container. Pass an absolute `USER_C_MODULES` path to a CMake file that includes `firmware/core/micropython.cmake` and, for the QEMU scheduler-hold check, `firmware/feasibility/esp_timer_latch/micropython.cmake`. C1 uses the existing timer fixture for the scheduler-hold witness.
4. For the profiling build add `CONFIG_FREERTOS_GENERATE_RUN_TIME_STATS=y` and `CONFIG_FREERTOS_RUN_TIME_STATS_USING_ESP_TIMER=y`. For the control, use a separate build directory and omit these two settings. Assemble each 8 MiB image with its own bootloader and partition table and a prepared FAT volume.

| ESP-IDF | Docker Hub manifest digest |
| --- | --- |
| 5.5.6 | `docker.io/espressif/idf@sha256:bf72fe7a15c22849a9a94147301165a545fb8905d97c176cf748e3e4614cac84` |
| 5.5.4 | `docker.io/espressif/idf@sha256:b9f2d6ea1c19e0c9f7959bdb74a9e3c775642f9d0f3b841937c5fa3363db892b` |

Run with Espressif QEMU from the checkout.

```sh
python -m scripts.qemu_mbuild_smoke --qemu /path/to/qemu-system-xtensa \
    --flash /path/to/flash.bin --native-core
```

The witness checks the fixture battery via existing Link, 10,000 correlated pings, 20 new sessions, UART2 ownership, Python compute and GC, a held MicroPython scheduler, corruption and silence, valid zero, and progress through failed startup and soft reset. It runs on a disposable flash copy. UART2 replies have no transaction identifier. The native task discards pending bytes before a new request and rejects reads after the deadline. The physical response bound and multi-device arbitration remain C2 qualification work.

## QEMU evidence

On Espressif QEMU 9.2.2, the ESP-IDF 5.5.6 profile passed 10,000 tagged Link pings, 20 reconnects and 228 UART2 polls. The cache advanced during both 800 ms VM workloads and during two scheduler holds. The witness verified stale reporting on a corrupt reply and silence, distinguished a valid zero, and kept the sequence running across soft reset with a failing startup. The profile observed the task on CPU 0 and MicroPython on CPU 1. Its two reply deadline misses came from the injected faults. The longest observed transaction was 90.09 ms, including the final UART wait tick. The minimum free acquisition stack was 2,324 bytes and the minimum free internal heap was 237,068 bytes.

The 5.5.6 application used 626,640 bytes with profiling and 624,640 bytes without it, including the scheduler-hold fixture in both builds. A paired test alternated build order across three runs per build on the same host CPU set. Each run performed 256 timed Link pings and the same workload and recovery checks. Median per-run p50/p95/p99/max wall RTT in milliseconds was 9.992/10.593/10.877/11.098 with profiling and 9.995/10.670/11.017/11.169 without it. These QEMU timings establish a functional regression baseline. Profiling overhead on revision 1.0 remains a physical bench gate.

The 623,920-byte ESP-IDF 5.5.4 build also passed the workload and recovery checks with 128 pings and 20 reconnects. Both builds retain the SPIRAM cache workaround, the two 3 MiB application slots and the 1,984 KiB shared FAT volume. The 5.5.6 build is the C1 candidate. The earlier 623,808-byte MicroPython 1.28.0 / ESP-IDF 5.4.2 witness remains available as the v0.1 reference.
