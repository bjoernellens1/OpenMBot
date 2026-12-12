# Architecture

Status: target design unless marked implemented. The first slice implements the Python simulator and a read-only virtual starter shield.

## 1. System context

```mermaid
flowchart TD
  Python[Python SDK] --> API[Robot API]
  ROS[ROS 2 host bridge] --> API
  Web[Web control] --> API
  API --> Stock[Stock adapter: USB first]
  API --> Native[Open firmware adapter]
  API --> Sim[Simulator: initial slice]
  Stock --> Vendor[CyberPiOS]
  Native --> Runtime[Native runtime and safety]
  MP[MicroPython] --> Runtime
  Runtime --> Drivers[Hardware drivers]
  Drivers --> Robot[mBot2 and mBuild]
  Vendor --> Robot
```

Host ROS 2 bridge first, no ROS dependency in the portable core. Use standard messages, REP-103/105 frames, a single publisher for each TF edge and the same motion safety path. Future micro-ROS is optional, assessed against host bridge for memory, jitter and value. Future Blockly generates SDK code or integrates upstream visual tools.

## 2. Allowed dependencies (target)

```mermaid
flowchart TD
  Clients[SDK / ROS / UI] --> Backends[Backend adapters]
  Backends --> Core[Portable types and robotics algorithms]
  Backends --> Protocol[Protocol and device libraries]
  Firmware[ESP-IDF / MicroPython integration] --> Runtime[Native runtime]
  Runtime --> Core
  Runtime --> Protocol
```

Core must not depend on transports, specific boards, UI, ROS, Python or ML frameworks. F3 talks to stock CyberPiOS; mBuild talks to peripherals; do not conflate them. Start with Python and introduce portable Rust/native crates only for real reuse, resource/safety constraints or measured benefit. Keep ESP-IDF and MicroPython upstream; qualify Xtensa linkage on the original silicon. Prefer existing upstream runtime where it fits. C adapter fallback is permitted. No empty crates or binding packages.

## 3. Managed runtime (target)

```mermaid
flowchart TD
  Sensors[Physical samples] --> Valid[Timestamp and validity]
  Valid --> State[Estimator and optional maps]
  State --> Apps[Navigation / telemetry]
  Apps --> Cmd[Command request]
  Clients[SDK / MicroPython / ROS] --> Cmd
  Cmd --> Owner[Ownership and expiry]
  Owner --> Safety[Independent safety supervisor]
  Valid --> Safety
  Safety --> Act[Bounded actuator commands]
  Act --> Motors[Motor hardware]
```

Native watchdog independent of Python/ROS/network execution. Stock backend uses only proven vendor-side enforcement; reduced guarantees must be explicit. Startup without motion, explicit arming, finite command lifetime and no auto-resume on reconnect. Stop latency requires physical qualification. No direct unmanaged motor path in normal operation.

## Minimal contracts

SI units, right-handed X forward/Y left/Z up. Acquisition time distinct from host receipt. Invalid, stale and unknown samples distinct. One authoritative estimate per output. Local hazard map and global dead-reckoning occupancy grid are separate concepts; do not claim SLAM without map-based localization. Versioned recordings preserve source/calibration. Introduce fields only when consumed; evolve with conformance fixtures.

## First slice

The Python example uses one planar differential-drive model in a rectangular room. A finite velocity command and explicit clock steps drive the pose, both wheel encoders, yaw rate and ideal lateral acceleration. A five-ray sonar beam reports the nearest modeled return within 3 m, with `None` for a missing echo. Wall contact stops the modeled circular chassis and both wheels. These are software fixtures with illustrative dimensions. Hardware timing and safety require their own physical evidence.

The [virtual starter shield](../openmbot/virtual_mbuild.py) responds to battery and encoder-position queries on the mBuild UART stream. The QEMU smoke test feeds bytes from its UART2 socket into `StarterShield.feed()` and returns the resulting bytes to the guest. Encoder reads sample the same `Robot` used by the SDK simulator, with port 1 mapped to the left wheel and port 2 to the right for the virtual device. Reads leave the simulation clock and motion state unchanged. Further device commands require their own fixtures.

Run the smoke test from the checkout on a host with Unix sockets. Supply Espressif's Xtensa QEMU and a locally built 8 MiB emulated CONTROL flash with the bootloader, partition table, MicroPython application and prepared FAT volume. Keep the flash image private.

```sh
python -m scripts.qemu_mbuild_smoke --qemu /path/to/qemu-system-xtensa --flash /path/to/emulated-flash.bin
```

The test boots a disposable copy over virtual UART0 and runs the firmware driver over UART2. It verifies the driver's fallback on a corrupt checksum, the valid battery reply immediately afterward, and both encoder readings before and after a simulated turn. The JSON report gives the versions, image SHA-256, observed results and pass status. A failed stage exits with status 1. Physical USB and sensor qualification require bench evidence.

## Emulated update and rollback

The [dedicated firmware plan](https://github.com/bjoernellens1/OpenMBot/pull/19) uses a separate 8 MiB emulated layout with confirmed application slot A, erased slot B and a prepared shared FAT volume. To repeat the update witness, supply that private image and a distinct compatible application binary. The host needs Espressif QEMU, `mcopy` and `fsck.fat`.

```sh
python -m scripts.qemu_ota_smoke --qemu /path/to/qemu-system-xtensa \
  --flash /path/to/emulated-flash.bin --candidate /path/to/second-app.bin
```

The witness stages the candidate on the disposable FAT copy. Add `--candidate-on-fat` to check and reuse an existing `/update.bin`, for example after uploading the file over a virtual UART. It must match `--candidate` byte for byte before QEMU starts.

The test verifies a bad digest leaves the selector and inactive slot unchanged, restarts after a partial write between blocks, and checks guest and host readback of a complete candidate. It then verifies rollback before confirmation, persistent boot selection after confirmation, and both slots' user files on the shared FAT volume. The JSON report records each passed check. A full-size application can take several minutes to write in QEMU. Physical update and restoration trials need separate bench evidence.

## Donor boundaries

Internal prototypes provide firmware/protocol knowledge, sensing, safety, odometry, mapping, calibration, exploration and simulation evidence. University-owned code and vendor artifacts are not assumed redistributable. Keep exact approved revisions, files and rights in the [provenance record](PROVENANCE.md). Keep private source details private. Use independent tests and permitted code. Research autonomy and large CAD assets remain outside the required production runtime.
