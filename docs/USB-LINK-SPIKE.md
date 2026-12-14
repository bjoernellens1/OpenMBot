# OpenMBot Link USB spike

The #7 witness boots a read-only MicroPython application from a disposable QEMU image. It uses binary UART0 during normal script execution and exposes firmware version, an echo, runtime status and optional starter-shield telemetry. A local USB client can return to the maintenance console.

## Wire format

Each frame is a zero delimiter, a COBS block, and another zero delimiter. The decoded bytes are the header, up to 32 bytes of payload, and a little-endian CRC-32 of the header and payload. The header is 14 bytes.

| Offset | Size | Field |
| --- | --- | --- |
| 0 | 1 | Protocol version, currently 1 |
| 1 | 1 | Operation, with bit 7 set for replies |
| 2 | 8 | Session token |
| 10 | 4 | Little-endian request sequence |

| Request | Operation | Payload | Reply payload |
| --- | --- | --- | --- |
| `HELLO` | 1 | Empty, using an all-zero session | Three MicroPython version bytes. When present, a fourth byte advertises battery support in bit 0, encoder support in bit 1, range support in bit 2 and the opt-in Core IMU in bit 4. |
| `PING` | 2 | Up to 32 bytes | Same bytes |
| `STATUS` | 3 | Empty | 32-bit MicroPython ticks in milliseconds and 32-bit free MicroPython GC heap in bytes, both little-endian |
| `MAINTENANCE` | 4 | Empty | Empty, followed by the friendly REPL |
| `READ_STATE` | 5 | Empty | 32-bit little-endian receipt ticks, validity byte, battery percent byte. Available when `HELLO` advertises battery support. |
| `READ_STATE` | 5 | One byte, `0x02` | 32-bit receipt ticks, a validity byte and two signed 32-bit encoder positions in degrees, all little-endian. Available when `HELLO` advertises encoder support. |
| `READ_STATE` | 5 | One byte, `0x04` | 32-bit receipt ticks, a validity byte and a 16-bit range in millimetres, all little-endian. Available when `HELLO` advertises range support. |
| `READ_STATE` | 5 | One byte, `0x10` | 32-byte coherent IMU snapshot. Available when `HELLO` advertises the IMU. |

`HELLO` makes a new session and echoes the sequence chosen by the client. A client starts with an unused hello sequence and checks the reply operation and sequence. Later replies must also match the current session. Requests within each session use increasing nonzero sequences. Negotiate a fresh session before sequence wrap or after reconnect. The device discards malformed frames, unsupported operations, and requests from stale sessions or sequences. Send requests one at a time. Tick values wrap at the MicroPython port's tick period.

The token correlates requests and CRC-32 detects accidental wire corruption. Neither authenticates callers. Use this prototype only on an explicitly enabled local console. The standalone script owns binary stdin and stdout until it returns to maintenance, where it restores Ctrl-C handling. On initial boot it emits four empty delimiters after disabling Ctrl-C capture. A fresh-boot test waits for this signal before sending binary input. On a reconnect to a running application, use a fresh `HELLO`. [MicroPython keyboard interrupt control](https://docs.micropython.org/en/v1.28.0/library/micropython.html#micropython.kbd_intr) · [MicroPython CRC-32](https://docs.micropython.org/en/v1.28.0/library/binascii.html#binascii.crc32)

For battery reads, validity 1 means a matching mBuild response with a percentage from 0 to 100. Validity 0 carries a zero placeholder and the probe reports `null`. That keeps an unavailable sample distinct from a measured 0%. Receipt ticks use the firmware clock. The mBuild reply carries neither a sensor timestamp nor a request sequence.

For encoder reads, validity bits 0 and 1 mark the left and right positions. An invalid position carries a zero placeholder. The host converts valid signed angles to radians and reports `null` for invalid positions. The firmware records receipt time after both sequential reads. The fixture's directions follow its simulated wheels. Physical mBuild direction and scaling still need bench verification.

For range reads, validity 1 carries 30–2,999 mm. Validity 0 carries a zero placeholder and the host reports `null`. The virtual peer converts the shared robot's range to a synthetic centimetre reply. It models no echo with the documented 300 cm saturation value. The guest treats saturation, a missing reply or a corrupt frame as unavailable. The on-demand fixture records the time the read attempt finished. Both ESP32 Link implementations multiply the binary32 centimetre sample by 10 in binary32, round to the nearest millimetre with ties to even, and cap a valid result at 2,999 mm. [Makeblock Sensor 2](https://support.makeblock.com/hc/en-us/articles/12403842075543-About-Ultrasonic-Sensor-2) · [Makeblock Python input API](https://support.makeblock.com/hc/en-us/articles/20072497351063-Input-modules)

### Opt-in Core IMU snapshot

Selector `0x10` reads one cache entry with receipt time and sequence shared by both vectors. Byte 0 identifies profile 1, the MPU6887 sensor frame with nominal emulated calibration. Byte 1 gives validity, with 0 for unavailable, 1 for fresh and 2 for stale. Bytes 2–9 are the unsigned firmware monotonic receipt in microseconds. Bytes 10–13 are the unsigned sample sequence. Bytes 14–31 are six signed 24-bit values at `0.00001` SI units per count, ordered acceleration X/Y/Z in m/s², then angular velocity X/Y/Z in rad/s. All multibyte fields are little-endian.

An unavailable snapshot has zero receipt, sequence and vector fields. A stale snapshot preserves receipt and sequence and zero-fills the vector fields. A fresh snapshot can contain valid zeros. `NativeRobot.read_imu()` returns both SI vectors and the original metadata, with `None` for expired or unavailable vectors. The receipt belongs to the firmware clock. A peer without the capability raises `NotImplementedError` before an IMU request is sent. See the [native IMU emulator trial](../firmware/core/README.md#opt-in-native-imu-trial) for scope.

## Emulated application boot

Build the [public QEMU flash image](PUBLIC-QEMU-IMAGE.md) from upstream MicroPython and ESP-IDF. From a checkout or extracted source archive, use `mcopy` to place the codec and startup application in a disposable copy with its FAT volume at `0x610000`.

```sh
probe_dir=$(mktemp -d /tmp/openmbot-link.XXXXXX)
cp /path/to/emulated-flash.bin "$probe_dir/flash.bin"
mcopy -i "$probe_dir/flash.bin@@0x610000" openmbot/link.py ::link.py
mcopy -i "$probe_dir/flash.bin@@0x610000" firmware/usb_link/main.py ::main.py
printf '%s\n' "$probe_dir/uart.sock"
/path/to/qemu-system-xtensa -nographic -machine esp32 -m 4M -monitor none -nic none \
  -serial "unix:$probe_dir/uart.sock,server=on,wait=on" -serial null \
  -drive "file=$probe_dir/flash.bin,if=mtd,format=raw"
```

In another terminal, pass the printed socket path to `python -m scripts.probe_link_qemu /path/to/uart.sock`. The probe waits through startup. It reports 10,000 correlated pings, all 256 payload byte values, recovery from malformed and stale frames, GC heap snapshots, wall-clock latency and Ctrl-C restoration. Use `--rounds 64` for a shorter traffic check. Stop QEMU when the probe exits.

The probe also closes and reopens the UART0 socket 20 times, alternating between a partial request and a complete request with an unread reply. Each new connection sends a fresh `HELLO`, skips any unrelated responses, sends a request from the old session, and then checks that the current session returns status with advancing firmware ticks. The reported recovery time runs from closing the old connection through receipt of that status. Use `--reconnects 0` to skip this step.

The November 2026 QEMU 9.2.2 build reproduced the run with MicroPython 1.28.0 at 4 MiB PSRAM. All 10,000 pings and 20 UART0 reconnects passed. Ping RTT p50/p95/p99 was 10.00/10.71/11.03 ms. Median reconnect recovery was 21.39 ms. Free MicroPython GC heap was 4,168,752 bytes before traffic and 4,139,968 bytes afterward. [QEMU build](https://github.com/espressif/qemu/releases/tag/esp-develop-9.2.2-20261109)

Run the end-to-end starter-shield witness with the same prepared image:

```sh
python -m scripts.qemu_mbuild_smoke --link --qemu /path/to/qemu-system-xtensa --flash /path/to/emulated-flash.bin
```

The witness stages `firmware/usb_link/link_shield.py` alongside the Link codec and startup application. The provider uses the upstream `machine.UART` API on the virtual UART2. It issues only the four fixture-backed read requests and bounds reply time and bytes consumed. The test checks battery, wheel angles and range at different simulated poses. It fragments one reply and injects corrupt and missing replies before checking recovery. The sonar test uses the query observed from the emulated CONTROL driver for subtype `0x630F` at fixture-selected block 1. Physical pin and baud settings, module discovery and physical telemetry remain open.

Before telemetry, the witness observes four 100 ms UART2 windows during host idle, an unsupported Link request with a valid CRC, UART0 detachment and a fresh `HELLO` on the same guest. It requires a quiet UART2, no reply to the unsupported request, unchanged virtual pose and encoders, and continued guest ticks after reconnect. The telemetry and maintenance checks then run on the reopened connection.

On November QEMU 9.2.2 with MicroPython 1.28.0, the witness read 48% battery, then wheel angles of 0°/0° and −60°/+60° on the virtual shield. Corrupting the right reply yielded −60°/unavailable, followed by −60°/+60° on the next sample. The guest returned to the maintenance console and accepted Ctrl-C.

The upstream-only MicroPython 1.28.0 image passed all twelve Link exchanges on November QEMU 9.2.2. The witness reported 1.50 m and 0.90 m at two modeled poses, with the 0.90 m reply fragmented. Out-of-range saturation, a corrupt checksum and UART2 silence each returned an unavailable reading. A fresh reply restored 0.90 m. The same image passed all four public SDK samples and reconnected to the running guest.

A run with the upstream generic image and the OpenMBot UART2 provider sampled the virtual battery, encoders and range before running the probe's traffic and reconnect sequence. All 10,000 pings, 256 payload byte values and 20 reconnects passed in November QEMU 9.2.2. Wall RTT p50/p95/p99 was 9.99/10.74/11.11 ms, and maintenance Ctrl-C worked after reconnect.

Run the same traffic and reconnect sequence on the [public USB-only Core image](PUBLIC-QEMU-IMAGE.md) with one command.

```sh
python -m scripts.qemu_mbuild_smoke --qemu /path/to/qemu-system-xtensa \
  --flash /path/to/emulated-flash.bin --link-soak
```

The runner stages Link on a disposable flash copy and serves the initial UART2 requests. To pass, it must read 48% battery, both encoders at 0 radians and 1.50 m range, complete 10,000 correlated pings and 20 UART0 reconnects, and restore Ctrl-C in maintenance. Use `--link-soak 64` for a shorter ping run with all 20 reconnects. The JSON report includes the initial samples, traffic and reconnect results, and firmware GC heap snapshots.

On November QEMU 9.2.2, the USB-only build passed 10,000 pings and 20 reconnects. Ping RTT p50/p95/p99 was 10.00/10.71/10.99 ms. Median reconnect recovery was 21.25 ms.

A previous November QEMU run using the CONTROL provider checked 1,001 virtual encoder snapshots. Both wheels were valid in 991 snapshots and only the right wheel was unavailable in the ten trials with an injected right-reply checksum fault. Median time from host query to reply was 9.99 ms and p95 was 10.94 ms for that build.

The test uses MicroPython startup to execute the application. Physical USB reconnect, operation alongside the existing hotspot runtime, and physical resource and latency measurements remain open.

## Read from the Python SDK

With QEMU serving Link on its virtual UART0 socket and a peer serving its virtual UART2, open the UART0 socket and pass it to `NativeRobot`:

```python
import socket
from openmbot import NativeRobot

with socket.socket(socket.AF_UNIX) as wire:
    wire.settimeout(10)
    wire.connect("/path/to/uart.sock")
    with NativeRobot.connect(wire, wait_for_startup=True) as robot:
        print(robot.read_sensors())
```

Use `wait_for_startup=True` for a fresh guest boot. Omit it when attaching to a running Link service. The adapter owns the stream and closes it on exit or on transport and reply errors. `read_sensors()` returns the same `SensorSample` as the stock and simulator adapters. The encoder pair and range arrive in separate exchanges. The timestamp records host receipt after the last exchange, and an unavailable channel is `None`. The adapter uses the capability byte to select requests. Physical motion and USB qualification remain deferred.

Run the public SDK witness with the same locally built image used by `--link`:

```sh
python -m scripts.qemu_mbuild_smoke --sdk --qemu /path/to/qemu-system-xtensa --flash /path/to/emulated-flash.bin
```

The witness checks 1.50 m at rest and 0.90 m after a simulated move. A checksum fault on the right wheel and a missing range reply leave the left encoder available. It then verifies that closing the host socket and connecting to the same guest restores all fields on the next valid sample.

For a local serial endpoint serving OpenMBot Link, install the same pySerial extra used by the stock adapter with `python -m pip install '.[stock-usb]'`. The following example uses a virtual port. Pass the exact device path created by your emulator or test fixture.

```python
from openmbot import NativeRobot

with NativeRobot.connect_usb("/dev/pts/3") as robot:
    print(robot.read_sensors())
```

The port uses 115200 baud and 8N1. The default opens a new Link session on a running peer. Pass `wait_for_startup=True` when the port opens before the startup marker. The Linux pseudoterminal test verifies startup noise handling, closure after a read timeout and rejection of an old reply on reconnect.

## Commands in the QEMU fixture

Use `NativeRobot.connect_emulated()` with the UART0 Unix socket of the dedicated motion fixture. Its HELLO capability bit `0x08` enables the emulated command methods. Standard Link firmware and `connect_usb()` provide read-only SDK access.

Call `arm()` on the current session before `command_velocity(linear_mps, angular_rps, duration_s)`. The command accepts signed velocities up to 0.4 m/s and 2 rad/s and a lifetime of 1–500 ms. The guest admits one active command at a time. `stop()`, a new HELLO and entry to maintenance clear the setpoint and disarm the session. A disconnect leaves any active lease subject to its independent timer deadline. A new connection always starts disarmed.

The fixture assigns operation 6 to ARM, 7 to DRIVE and 8 to STOP. ARM and STOP carry empty payloads. DRIVE carries little-endian `int16` linear mm/s, `int16` angular mrad/s and `uint16` lifetime ms. A correlated reply carries `0x01` for admission or `0x00` for refusal. The host can issue a corrected request after a refusal. A transport or reply error closes the session without retrying the command. The guest timer preserves the full unsigned 32-bit command sequence. The QEMU witness checks expiry at the ESP32 small-integer boundary and disarm on reconnect during a live lease admitted at the final sequence.

The SDK finishes an in-flight `read_sensors()` call before sending `stop()` on the same connection. A missing sonar reply returns an unavailable range after the guest's bounded UART2 read. The guest timer can expire the lease during that wait. A host exchange timeout closes the session and a waiting `stop()` reports the closed connection. The active setpoint remains subject to its timer, and reconnect starts disarmed.

## Sustained telemetry in QEMU

Run the workload against the [public Core image](PUBLIC-QEMU-IMAGE.md). Each cycle reads battery, both encoders and range. The virtual peer changes the battery value and steps the robot in a one-dimensional path that reverses every 500 steps. The test checks exact samples and advancing guest receipt ticks. A repeating schedule injects a corrupt right encoder reply, a truncated battery reply and a missing range reply. Each fault must affect only its own field, and the following cycle must recover.

```sh
python -m scripts.qemu_mbuild_smoke --qemu /path/to/qemu-system-xtensa \
  --flash /path/to/emulated-flash.bin --telemetry-samples 3334
```

Halfway through the workload the host detaches and opens a fresh session on the same guest. An old-session `READ_STATE` must leave both UARTs quiet. The report includes total replies, fault counts and wall-clock latency per cycle. The test returns to maintenance and checks Ctrl-C after the run. Use `--telemetry-samples 64` for a short run that exercises all three faults.

November QEMU 9.2.2 ran 3,334 cycles on the public USB-only image. The guest returned 10,002 Link sensor replies across 13,336 UART2 reads. Each of the 52 corrupt encoder, 52 truncated battery and 52 missing range replies produced the expected unavailable value. The next valid sample recovered every time. The workload took 113.04 s with cycle RTT p50/p95/p99 of 29.96/31.67/110.23 ms. The high percentile includes cases that wait for a peripheral timeout. [QEMU build](https://github.com/espressif/qemu/releases/tag/esp-develop-9.2.2-20261109)

A matched run used read-only QEMU memory snapshots and the exact application ELF to scan the FreeRTOS stack-fill pattern for MicroPython's `mp_task`. Out of 16,384 stack bytes, 13,076 remained untouched before the workload and 13,028 after it, including the initial task context in the written extent. At both snapshots, the internal 8-bit heap reported 277,167 free bytes and a 114,688-byte largest free block. The five regions' individual lifetime minima summed to 275,167 bytes. A separate boot matched the heap calculation against MicroPython's `esp32.idf_heap_info()`. These measurements cover the emulated telemetry workload.

## Wire-format comparison

The benchmark runs the same session handling code and read-only PING and STATUS workloads with different framing on fresh copies of the same CONTROL image. The test-only JSON codec sends a compact array with base64 session and payload fields, decimal numeric fields, a CRC-32 and a newline terminator. It bounds received lines to 96 bytes. The harness switches encoders and decoders for that trial and leaves the production codec and source image alone. [MicroPython JSON support](https://docs.micropython.org/en/v1.28.0/library/json.html)

```sh
python -m scripts.benchmark_link_wire --qemu /path/to/qemu-system-xtensa --flash /path/to/emulated-flash.bin
```

By default the harness alternates order over three pairs of fresh boots and uses 256 timed exchanges per workload and boot. Each boot checks rejection of a corrupted frame and a replay before timing. The JSON report records total wire bytes in each direction, emulated wall-clock RTT percentiles and two free-GC-heap snapshots. Use `--pairs 1 --samples 8` for a short smoke check. The heap snapshots reflect the loaded codecs and outstanding allocations. The same application binary is used in each trial.

On Espressif QEMU 9.0.0 with MicroPython 1.28.0, all 4,608 timed exchanges passed. Wire sizes are the mean combined bytes of one request and its reply. The p99 values are medians of the three per-boot p99 measurements.

| Workload | COBS bytes | JSON bytes | COBS p99 RTT | JSON p99 RTT |
| --- | ---: | ---: | ---: | ---: |
| PING with 4 bytes | 50.00 | 94.69 | 10.92 ms | 10.95 ms |
| PING with 32 bytes | 106.00 | 167.53 | 11.63 ms | 11.57 ms |
| STATUS | 50.00 | 91.49 | 10.96 ms | 11.18 ms |

COBS used 37–47% fewer wire bytes. The emulated median RTT was about 10 ms for all workloads. These runs measure the QEMU UART path. Physical USB latency, baud-rate effects and peak heap use remain open.
