# Native CyberPi bench decision

Decision for [issue #7](https://github.com/bjoernellens1/OpenMBot/issues/7). Continue read-only work with the installed MicroPython firmware. Keep managed motion disabled until the physical acceptance checks pass. Use the existing ESP-IDF/MicroPython path for the first native witness. A minimal C module is a feasible fallback if the runtime needs a native integration.

## Evidence on the tested robot

| Check | Result and scope |
| --- | --- |
| Boot and recovery | The live 8 MiB backup matched the device digest before the temporary stock boot. Both images booted. The open image and filesystem matched the baseline after stock boot, and the original selector was restored and verified. The later supervised full-image restoration is recorded below. |
| Installed resources | ESP32-D0WD silicon revision 1.0, MicroPython 1.28.0 and ESP-IDF 5.4.2. The open image leaves 56,736 bytes in its 2 MiB slot. The idle maintenance console reported 252,695 bytes of free internal heap. Control-load headroom and the exact installed source revision remain open. |
| USB maintenance | At 115200 baud, six reset trials returned 600 of 600 tagged replies across the two chassis power states. The repository bench tool then returned 300 of 300 across three resets with chassis power unrecorded. Some startup captures contained garbled bytes. A clean cable-reconnect series remains open. |
| Binary UART in maintenance | A temporary raw REPL probe used polled binary standard I/O at 115200 baud. All 256 byte values echoed exactly in a single sweep. Ctrl-C interrupted a test loop after the interrupt was restored, and a final reset returned to the normal hotspot marker. Application-mode UART ownership and sustained binary traffic remain open. |
| Read-only mBuild | The powered shield returned battery and both encoder readings. Two address sweeps returned zero valid ultrasonic samples. A response at address 0 decoded as a generic protocol frame. |
| Expiry path | The deployed drive route uses the finite-duration adapter. On the board, the adapter and encoder produced bounded wheel frames through a recording transport. The real shield's expiry and stopping behavior remain unverified. |
| C linkage | The upstream C example linked into an Xtensa ESP32 MicroPython 1.28.0 build with ESP-IDF 5.4.2. ELF symbols confirmed registration and linked code. The build used the generic SPIRAM board configuration and stayed off the robot. |

## UART source findings

Upstream MicroPython 1.28.0 routes bytes from the ESP32 REPL UART interrupt to its standard-input ring, with the configured interrupt byte handled first. Text standard I/O translates line endings. The optional binary buffers preserve byte values but reads wait for the requested byte count. A read-only MicroPython candidate can poll the binary stream and read only bytes known to be available, with Ctrl-C interception disabled during protocol ownership and restored on maintenance entry. The maintenance test above confirms binary buffers and interrupt restoration on the installed build. The next witness must keep logs and REPL traffic out of application frames while the normal runtime is active. [ESP32 UART source](https://github.com/micropython/micropython/blob/v1.28.0/ports/esp32/uart.c) · [Standard I/O source](https://github.com/micropython/micropython/blob/v1.28.0/shared/runtime/sys_stdio_mphal.c) · [Keyboard interrupt control](https://docs.micropython.org/en/v1.28.0/library/micropython.html#micropython.kbd_intr)

## Controlled firmware size builds

An isolated CyberPi CONTROL build with MicroPython 1.28.0 and ESP-IDF 5.4.2 reproduced the historical no-Bluetooth, no-LVGL image at **1,478,096 bytes**. Its partition table matched the table from the verified device backup byte for byte. The build fits the initial 1.50 MiB target with 586,288 bytes of growth left after the 32 KiB reserve. The exact source and feature set of the installed image remain unverified, so the historical build is the comparison baseline for this series.

| Build | Single change from the comparison build | Flashed `.bin` bytes | Bytes saved |
| --- | --- | ---: | ---: |
| B1 | Reproduce historical CONTROL | 1,478,096 | — |
| B2 | Use a smaller frozen-module allowlist and retain the standard ESP32 modules, asyncio, networking and NeoPixel | 1,469,904 | 8,192 versus B1 |
| B3 | Disable `btree` | 1,446,384 | 23,520 versus B2 |
| B4 Core candidate | Remove the network runtime and frozen services | 614,928 | 831,456 versus B3 |
| B5 Nano | Enable Newlib Nano formatting. Fails the 64-bit C formatting check. | 1,411,984 | 34,400 versus B3 |
| B5 runtime logging | Change default runtime logging from ERROR to WARN and retain the compile-time maximum of INFO | 1,446,384 | 0 versus B3 |
| B5 compiled logging | Lower the compile-time maximum from INFO to WARN and retain the default of ERROR | 1,434,592 | 11,792 versus B3 |

The compiled variants preserve the build partition layout and the configured compatibility with the bench ESP32 revision. Build inputs, ELF files, maps and ESP-IDF size reports stay local. [ESP-IDF size guide](https://docs.espressif.com/projects/esp-idf/en/v5.4.2/esp32/api-guides/performance/size.html)

For runtime checks, place each existing application binary in slot A of a disposable copy of the dedicated 8 MiB emulated image and leave its bootloader and FAT volume in place. In November QEMU 9.2.2 at 4 MiB PSRAM, the original and dedicated B1 builds, B2, B3, B5 Nano and B5 compiled logging each passed `qemu_mbuild_smoke --sdk` and `qemu_mbuild_smoke --link`. Each image completed four SDK and twelve Link exchanges over virtual UART0 and UART2, including missing and corrupt samples, reconnect, and return to the maintenance console with Ctrl-C restored. [SDK and Link smoke commands](https://github.com/bjoernellens1/OpenMBot/pull/39)

Three paired fresh boots compared original-layout B1 with B5 Nano using 256 correlated four-byte Link pings per boot. Median per-boot p50/p95/p99 wall RTT was 10.00/10.69/11.10 ms for B1 and 10.00/10.74/11.05 ms for B5 Nano. The median free MicroPython GC heap before and after the traffic was 4,167,712 and 4,149,072 bytes for B1, and 4,167,680 and 4,145,424 bytes for B5 Nano. B5 Nano was 66,112 application bytes smaller.

Separate B3 and B5 Nano builds with an identical C witness differed only in `CONFIG_NEWLIB_NANO_FORMAT`. Full Newlib's `vsnprintf` returned `-4294967301` for `%lld` and `4294967301` for `%llu`. Nano returned `ld` and `lu`. Both passed the 32-bit control. The Core candidate keeps full Newlib. In three idle boots of each unmodified build, B3 and B5 Nano had 254,855 and 255,879 bytes of free internal heap respectively. Both had a 110,592-byte largest internal free block and 4,134,464 bytes of free PSRAM-capable heap. [ESP-IDF Newlib Nano limitations](https://docs.espressif.com/projects/esp-idf/en/v5.4.2/esp32/api-guides/performance/size.html#newlib-nano-formatting)

### USB-only Core candidate

Build from B3 with MicroPython 1.28.0 and ESP-IDF 5.4.2. Set `MICROPY_PY_NETWORK`, `MICROPY_PY_NETWORK_WLAN`, `MICROPY_PY_NETWORK_LAN` and `MICROPY_PY_ESPNOW` to zero in the board config. Omit the network, socket, lwIP patch and ESP-NOW sources and the corresponding lwIP linker hooks from the ESP32 port. Freeze the boot and filesystem modules, asyncio, NeoPixel and board drivers. Omit the networking bundle, hotspot and HTTP helpers, and teleoperation services. Start the existing read-only Link app from the local FAT volume. The linked app has no Wi-Fi, lwIP or mbedTLS component contribution in `idf.py size-components`. The ESP-IDF build still compiles dependency archives.

With the same dedicated QEMU bootloader and FAT volume, the 614,928-byte candidate passed the four SDK, twelve Link and six maintenance exchanges over virtual UART. The maintenance test exercised dynamic Python evaluation and FAT file writes and reads. It verified that `network`, `socket`, `ssl`, `webrepl`, `espnow` and `teleop` were unavailable, while the LCD driver imported and UART, I²C, SPI, timers and watchdog APIs were present. In that run the internal free heap was 279,587 bytes with a 118,784-byte largest free block. Free PSRAM-capable heap was 4,134,464 bytes. Physical display, power and motion remain outside this check.

A separate build used the dedicated partition table and enabled rollback, with the same application size. For an empty 8 MiB emulated flash, stage that build's bootloader, partition table, initial OTA metadata and slot A application, and provision a 1,984 KiB volume using `mkfs.fat -F 12 -S 4096`. The fresh image passed SDK, Link and maintenance on the same virtual UARTs. Slot A mounted the volume, wrote a marker and read it after a cold reboot. The extracted FAT passed `fsck.fat -n`.

Using the Core bootloader with the prior CONTROL application in slot A, `scripts.qemu_ota_smoke` staged the Core candidate on the virtual FAT. The guest rejected a bad digest without writing, kept slot A after an interrupted three-block write, and verified the complete candidate in slot B. An unconfirmed Core boot rolled back to A, while confirmation kept B selected after restart. Slot A's image and files written by both applications remained intact. The FAT consistency check passed. [OTA witness](https://github.com/bjoernellens1/OpenMBot/pull/27)

Three paired QEMU boots sampled both encoders and range 64 times per build per boot. All 192 samples per variant passed. The medians of the per-boot p50/p95/p99 SDK read times were 19.97/21.21/23.88 ms for B3 and 20.00/20.96/24.34 ms for Core. These measurements cover the same modeled geometry and virtual UART workload.

A separate public-source profile builds a 621,840-byte USB-only app from upstream MicroPython and ESP-IDF with an OpenMBot UART2 provider. It passed the read-only Link and SDK tests and the update and rollback witness in QEMU. The measurements above use the CONTROL-derived application and its fixture driver. Use the public profile to reproduce the emulator tests without a private firmware checkout. [Public QEMU build and evidence](https://github.com/bjoernellens1/OpenMBot/pull/42)

### Filesystem bytecode witness

The pinned MicroPython 1.28.0 `mpy-cross` emitted three portable v6.3 modules for the read-only Link witness. The standard `mpremote fs cp` command installed them and an 18-byte `main.py` launcher through the virtual UART. Fresh boots of both dedicated application builds loaded the bytecode from FAT. Each passed ten battery cases through UART2, returned 48% again after 20 UART0 reconnects, and restored Ctrl-C in the maintenance console. The running slot was identified independently through the MicroPython partition API. [Link source](https://github.com/bjoernellens1/OpenMBot/pull/25) · [MicroPython bytecode compatibility](https://docs.micropython.org/en/v1.28.0/reference/mpyfiles.html) · [mpremote filesystem commands](https://docs.micropython.org/en/v1.28.0/reference/mpremote.html#fs)

| Files on FAT | Source install | Bytecode install |
| --- | ---: | ---: |
| Link codec | 4,139 bytes | 1,607 bytes |
| Startup application | 1,266 bytes | 620 bytes |
| Battery provider | 940 bytes | 512 bytes |
| Launcher | Included in startup application | 18 bytes |
| Total logical file size | 6,345 bytes | 2,757 bytes |

Both installations used 16,384 bytes of allocated data clusters on the test FAT volume. The bytecode install reduced the logical file size. Peak heap and application binary size were outside this comparison.

A separate boot with an incompatible `link.mpy` version reached the standard maintenance console and could still read the fixture file. Replacing just that module over the virtual UART with `mpremote` restored Link at the next boot and preserved the file.

## Dedicated layout validation

The read-only installation primary is MicroPython 1.29.0 with ESP-IDF 5.5.6 on the dedicated 8 MiB layout. It uses two 3 MiB app slots and shared LittleFS v2. The exact hardware-rate image passed QEMU cold boot and native Link and mBuild checks. The matching read-only A/B pair passed bad-digest rejection, a cut inside a sector write, full inactive-slot readback, rollback after slot corruption, a cut during confirmation and confirmed boot with user files intact. Keep ESP-IDF 5.5.4 and FAT12 as separately tested fallbacks. The supervised Core installation passed full 8 MiB flash verification before boot. Physical Link reported battery and both encoders with chassis power on, accepted a fresh session after USB replug, and recovered a LittleFS file after hard reboot. The native sonar reported unavailable with a target present. Physical A/B update behavior remains pending. [Physical Core evidence](https://github.com/bjoernellens1/OpenMBot/issues/61) [Focused QEMU evidence](https://github.com/bjoernellens1/OpenMBot/pull/122)

The original factory archive and the later dual-boot backup are distinct 8 MiB images with matching recorded SHA-256 checksums. The factory archive documents two identical reads. Its recorded device identity agrees with four later bench records. ESP-IDF decoded the two different partition tables. Esptool confirmed valid checksums and embedded digests for the archived factory bootloader and both application images. Image data, identifiers and checksums stay private.

A fresh private GitHub fetch reproduced the factory blob and its pinned local SHA-256. The retained dual-boot image reproduced the previously decoded partition table. The known archive's 87 reachable commits contained one full-size flash blob, the raw factory image. The factory and pre-install dual-boot archives satisfy the recovery gate. The supervised factory restore verified all 8 MiB against the device-matched archive before boot, then verified normal stock boot, mBlock detection and a non-actuating program. [Stock restore evidence](https://github.com/bjoernellens1/OpenMBot/issues/61)

ESP-IDF 5.4.2 `gen_esp32part.py --flash-size 8MB` accepted and decoded the earlier six-partition FAT layout. A separate CONTROL build produced that exact table, an application of **1,478,096 bytes**, and a bootloader with application rollback enabled. The candidate kept the configured ESP32 revision compatibility. It has not booted on hardware.

MicroPython 1.28.0 selects `vfs` by name and formats a blank partition with that label as LittleFS even when the table type is FAT. A private **1,984 KiB FAT12** image with **4 KiB sectors** passed host consistency checking and file readback. The FAT12 fallback needs explicit provisioning on first install. Both filesystems preserve the shared volume during ordinary A/B updates. [MicroPython filesystem initialization](https://github.com/micropython/micropython/blob/v1.28.0/ports/esp32/modules/inisetup.py) · [Dedicated installation and recovery gate](../ROADMAP.md#dedicated-openmbot-installation)

Espressif QEMU 9.0.0 from the ESP-IDF 5.4.2 tool catalog booted two distinct dedicated MicroPython builds to the console from the proposed flash layout. Slot A mounted the preformatted shared FAT and wrote a test file. Slot B booted pending verification, read the file and wrote a second file. With B left unconfirmed, a fresh emulator start booted slot A, marked B aborted and retained both files. On a subsequent trial, confirming B with the standard MicroPython OTA API kept it selected after a restart. Independent host `fsck.fat` and readback passed on the final virtual volume. This first test staged both applications in a virtual flash file and exercised slot selection, shared storage, confirmation and rollback. [Espressif QEMU](https://github.com/espressif/esp-toolchain-docs/blob/main/qemu/esp32/README.md)

### Guest-written update and rollback

Starting from a confirmed A slot and erased B slot, the guest read a candidate staged on the disposable FAT volume. A SHA-256 mismatch left the B slot and both OTA metadata sectors byte-for-byte unchanged. Stopping between blocks after three 4 KiB writes left only the matching candidate prefix in B and preserved the selector. A fresh emulator boot returned to A and read its user file.

The guest then wrote all 1,454,592 candidate bytes to B through the standard MicroPython partition API. It selected B after full readback matched the expected SHA-256. Independent host readback matched the candidate byte for byte and verified the original A slot was unchanged. B wrote a second FAT file before rebooting unconfirmed. The bootloader rolled back to A, which read both files. After selecting and confirming B again, the next boot retained B and both files. A read-only `fsck.fat` check passed. [MicroPython partition API](https://docs.micropython.org/en/v1.28.0/library/esp32.html#flash-partitions)

A second run transferred the complete 1,454,592-byte candidate over virtual UART into FAT in about 396 seconds. The guest verified SHA-256, independent host FAT readback matched the candidate byte for byte, and B was still erased. This wall time measures QEMU with the buffered receiver. The rollback witness reused the preserved FAT image via `--candidate-on-fat` and passed the interrupted write, full inactive-slot readback, rollback and confirmed boot checks with both user files intact. The later LittleFS run covered a cut inside a sector write. Interrupted physical app-slot updates remain untested. [Repeatable QEMU witness](https://github.com/bjoernellens1/OpenMBot/pull/27)

## Firmware emulator UART2 spike

The checksum-verified Linux release of Espressif ESP Emulator v1.5.0 booted the dedicated CONTROL image to the MicroPython prompt. Its published serial part attached to UART1 and replied at the configured GPIO pair. The same part and pins on UART2 returned no bytes, and the emulator reported no UART attachment. The release archive contains the prebuilt executable. The public repository supplies the helper sources, and the executable's source and distribution terms remain unverified. [ESP Emulator v1.5.0](https://github.com/espressif/esp-emulator/releases/tag/v1.5.0) · [Virtual serial documentation](https://github.com/espressif/esp-emulator/blob/v1.5.0/docs/guides/PARTS.md#wire-a-serial-part)

Espressif QEMU 9.0.0 maps its third serial endpoint to UART2. The dedicated MicroPython build used its default mBuild UART transport and emitted the exact starter-shield battery request in the public fixture three times. A host peripheral returned the captured 48% reply and a valid synthetic 55% reply. The actual firmware driver decoded both. A corrupt checksum was rejected and the legacy driver returned its default value. This qualifies the emulated UART2 path for the first virtual mBuild device. The result exercises byte transport and decoding in emulation. Bus timing, electrical behavior, normal application telemetry and physical sensors remain unqualified. [QEMU serial routing](https://github.com/espressif/qemu/blob/esp-develop-9.0.0-20240606/hw/xtensa/esp32.c) · [Battery fixture](../tests/fixtures/mbuild-battery-level.json)

## Emulated motion and timer evidence

In November QEMU 9.2.2, the installed-style CONTROL guest rejected omitted and zero lifetimes and emitted one timed two-wheel request per valid command. The virtual UART2 observer decoded 8 and 12 RPM with 50 ms and 150 ms lifetimes. No follow-up frame arrived during guest waits beyond either deadline. An explicit stop produced a separate frame. The simulator used the decoded lifetime to stop its virtual wheels. The physical starter shield's deadline enforcement remains open.

The inert C timer witness uses an ESP-IDF task-dispatched one-shot. It records a timestamp and callback count while the MicroPython scheduler is locked and the interpreter task is delayed in C. The timer task and interrupts continue running. This exercises scheduler independence with a memory latch. Physical wheel stopping and target scheduling latency remain separate checks. [ESP-IDF timer dispatch](https://docs.espressif.com/projects/esp-idf/en/v5.4.2/esp32/api-reference/system/esp_timer.html)

Activate ESP-IDF v5.4.2 with esptool available. Set `OPENMBOT` to the absolute path of this checkout and `QEMU` to Espressif's Xtensa QEMU executable. Fetch and build MicroPython v1.28.0 in a disposable directory. [MicroPython C module setup](https://docs.micropython.org/en/v1.28.0/develop/cmodules.html)

```sh
probe_dir=$(mktemp -d /tmp/openmbot-timer.XXXXXX)
git clone --depth 1 --branch v1.28.0 https://github.com/micropython/micropython.git "$probe_dir/source"
test "$(git -C "$probe_dir/source" rev-parse HEAD)" = e0e9fbb17ed6fd06bb76e266ae554784c9c80804
esp32="$probe_dir/source/ports/esp32"
make -C "$probe_dir/source/mpy-cross" -j 6
make -C "$esp32" BOARD=ESP32_GENERIC BOARD_VARIANT=SPIRAM submodules
make -C "$esp32" -j 6 BOARD=ESP32_GENERIC BOARD_VARIANT=SPIRAM \
  USER_C_MODULES="$OPENMBOT/firmware/feasibility/esp_timer_latch/micropython.cmake"
(
  cd "$esp32/build-ESP32_GENERIC-SPIRAM"
  python -m esptool --chip esp32 merge_bin --fill-flash-size 4MB \
    -o "$probe_dir/flash.bin" @flash_args
)
"$QEMU" -nographic -machine esp32 -m 4M -monitor none -serial stdio \
  -drive "file=$probe_dir/flash.bin,if=mtd,format=raw"
```

In the emulated MicroPython console, run:

```python
from native_timer_latch import probe

for deadline_ms, hold_ms in ((20, 120), (50, 150), (80, 180)):
    start, fired, resume, count = probe(deadline_ms, hold_ms)
    assert count == 1 and start + deadline_ms * 1000 <= fired < resume
    print(deadline_ms, fired - start, resume - fired)
```

The last two columns are microseconds from timer start to expiry and from expiry to the end of the C hold. The timer module belongs only to the feasibility build.

On November QEMU 9.2.2, the standalone module ran in a fresh 1,528,704-byte generic ESP32 SPIRAM build. Each timer fired once while the MicroPython scheduler was locked.

| Deadline | Callback after start | Callback before end of C hold |
| ---: | ---: | ---: |
| 20 ms | 20.888 ms | 102.852 ms |
| 50 ms | 50.151 ms | 109.155 ms |
| 80 ms | 80.157 ms | 108.707 ms |

### Command expiry across a virtual Link session

The QEMU-only guest records an active command generation in memory. An ESP-IDF one-shot clears it while the MicroPython scheduler is held. The fixture uses the existing Link frame and session checks. Its test payloads live in the fixture, and the normal Link application stays read-only.

Keep this watchdog checkout and the public Core build checkout separate. Prepare the MicroPython source from the Core revision using its patch and partition table. Keep the recipe's `work` and `idf_image` variables in the same shell and replace its Podman build command with the block below. [Public USB-only Core build recipe](https://github.com/bjoernellens1/OpenMBot/blob/32be9106115482f0d265f13e71df4d1ad037c3c0/docs/PUBLIC-QEMU-IMAGE.md)

```sh
timer_checkout=/absolute/path/to/OpenMBot-watchdog
git -C "$timer_checkout" archive HEAD firmware/feasibility/esp_timer_latch |
  tar -xf - -C "$work"
podman run --rm --userns=keep-id --volume "$work:/work:Z" \
  --workdir /work/source/ports/esp32 "$idf_image" sh -ec '
    make -C ../../mpy-cross -j 6
    make BOARD=ESP32_GENERIC BOARD_VARIANT=SPIRAM submodules
    make -j 6 BOARD=ESP32_GENERIC BOARD_VARIANT=SPIRAM \
      USER_C_MODULES=/work/firmware/feasibility/esp_timer_latch/micropython.cmake
  '
```

Pack the image using the public Core recipe. Fresh matched builds measured 621,840 bytes for Core and 623,344 bytes with the timer fixture, an increase of 1,504 bytes. The effective SDK configuration and partition binaries were byte-identical. From the watchdog checkout, stage the fixture on the FAT volume of a disposable copy.

```sh
scratch=$(mktemp -d /tmp/openmbot-deadline.XXXXXX)
cp /path/to/emulated-flash.bin "$scratch/flash.bin"
mcopy -o -i "$scratch/flash.bin@@0x610000" openmbot/link.py ::link.py
mcopy -o -i "$scratch/flash.bin@@0x610000" firmware/feasibility/virtual_motion/main.py ::main.py
"$QEMU" -nographic -machine esp32 -m 4M -monitor none -nic none \
  -serial "unix:$scratch/uart0.sock,server=on,wait=on" -serial null \
  -serial "unix:$scratch/uart2.sock,server=on,wait=off" \
  -drive "file=$scratch/flash.bin,if=mtd,format=raw"
```

In another terminal, pass the two socket paths to `python -m scripts.qemu_virtual_motion`, with UART0 first. The JSON report checks a 300 ms command across a 420 ms scheduler hold, expiry while the host is detached, and cancellation on explicit stop, fresh HELLO and maintenance. It rejects commands while disarmed, malformed input, a duplicate sequence and a retired session. Both state snapshots bracket the hold inside C. The guest keeps UART2 quiet, and the witness measures a memory latch on the timer task. Physical actuator timing still requires bench evidence.

Five fresh boots in November QEMU 9.2.2 passed all 19 state checks. Each C hold started with an active command and zero expirations and ended idle with one expiration before the scheduler resumed. The measured hold intervals spanned 428.194–428.977 ms. Each detached command added one more expiration. Explicit stop, session replacement and maintenance canceled their active commands without incrementing that count.

The normal Link app on the same compiled image echoed the fixture payloads as ordinary pings. The latch remained idle with zero expirations, and UART2 stayed quiet.

### Virtual wheel output from the native latch

The host can observe the native latch through the local QEMU monitor and project it onto the existing `Robot` model. A nonzero generation drives both virtual wheels at a fixed forward speed. A zero generation stops them. The host samples the actual guest memory word independently of the Link console, so it can observe expiry while a C hold is in progress or after UART0 disconnects. The model's own command deadline is outside the observation window.

Set the QEMU `-monitor` argument to `unix:$scratch/monitor.sock,server=on,wait=off`. Supply `readelf` and the unstripped `micropython.elf` from the exact image build.

```sh
python -m scripts.qemu_virtual_motion "$scratch/uart0.sock" "$scratch/uart2.sock" \
  --monitor "$scratch/monitor.sock" --elf /path/to/micropython.elf
```

In three fresh QEMU runs the projected wheels advanced, then both stopped before the scheduler hold reply. They also stopped while UART0 was detached and stayed stopped through reconnect and an old-session request. Pose and both encoders held steady after each stop. The projected travel was 27.18–27.39 mm during the hold case and 29.11–29.28 mm during the disconnect case. These distances use the model's 0.1 m/s setting and host observation times. UART2 remained quiet.

A separate clean public Core build with the same timer module passed all 19 checks on each of three more QEMU boots. The 300 ms lease expired during the 428.048–428.817 ms C holds while the MicroPython scheduler was still locked. Both projected wheels also stopped during detachment and stayed stopped through reconnect and a retired-session request.

## Native SDK motion in QEMU

The same native SDK session reads UART2 sensor samples and sends bounded velocity and stop requests. The timer module exposes one aligned word containing the admitted signed linear and angular setpoints. The host samples that guest memory through the local QEMU monitor and uses the existing simulator for wheel kinematics and UART2 telemetry. The motor output in this fixture is a memory word.

Follow the [public Core build recipe](PUBLIC-QEMU-IMAGE.md). Copy the native module into the recipe work directory, then add `USER_C_MODULES=/work/esp_timer_latch/micropython.cmake` to the final `make` invocation inside the ESP-IDF container. Keep the unstripped ELF with the assembled flash image.

```sh
cp -r "$openmbot_checkout/firmware/feasibility/esp_timer_latch" "$work/"
```

Run the SDK witness with the matching 8 MiB emulated flash and application ELF. It stages the motion fixture, standard Link runtime and virtual mBuild provider on a disposable copy.

```sh
python -m scripts.qemu_sdk_motion --qemu /path/to/qemu-system-xtensa \
  --flash "$work/flash.bin" --elf "$build/micropython.elf"
```

Three fresh QEMU 9.2.2 boots verified an in-place turn at −3/+3 rad/s, a reverse at −3.33 rad/s on both wheels, and sensor reads on the same connection. STOP cleared an active lease. With the interpreter held for 458.368–459.383 ms, the observer saw zero setpoint before the diagnostic call returned. A detached session also expired. Malformed commands, out-of-bounds inputs, attempted renewal and stale requests preserved the observed output. Reconnect started disarmed. The witness verifies the source image digest after a run.

The matched public Core build was 623,616 bytes, 272 bytes above the earlier timer witness, with the same effective SDK configuration and partition table. The legacy 19-state watchdog witness and the normal read-only SDK witness also passed on this build. [Emulated Link commands](USB-LINK-SPIKE.md#commands-in-the-qemu-fixture)

### Shared sensing, turn and stop example

The QEMU witness also runs the same SDK calls on the direct simulator and the synthetic stock F3 motion fixture. Each backend reads its sensors, requests a finite turn, stops before expiry and reads the resulting wheel angles and range. The software fixture packages motion commands only for `VirtualSerial`. The stock USB SDK continues to offer read-only telemetry.

Run the two host-only cases with `python -m scripts.motion_example`. The `qemu_sdk_motion` command above reports those cases and the native guest result together.

## Physical acceptance still open

- Confirm the ultrasonic module has a working mBuild connection. Record fresh readings at two measured target distances with chassis power on.
- Repeat the USB maintenance check after physical disconnect and reconnect. Record startup output quality and exact reply counts.
- With physical supervision, verify bounded motion and independent stopping after expiry, host stall, disconnect and reconnect. Record actual wheel-stop timing and return to normal open firmware.

Keep raw logs and recovery images local. The [bench issue](https://github.com/bjoernellens1/OpenMBot/issues/7#issuecomment-7625931328) contains the sanitized evidence and limitations.
