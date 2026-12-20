# Donor provenance and reuse

Proposed decision for [G0 issue #2](https://github.com/bjoernellens1/OpenMBot/issues/2).

Use a small OpenMBot USB adapter and independently produced F3 fixtures for the stock slice. Use the existing open firmware installation for the bounded native bench, with local backups and observed hardware behavior as evidence. Collect mBuild fixtures independently of F3. Keep the current deterministic Python simulator and develop any required portable robotics code in OpenMBot with independently sourced tests.

## Public upstream review

| Source and reviewed revision | Declared repository license | Decision |
| --- | --- | --- |
| [openbricks](https://github.com/1e0ng/openbricks/tree/915f7aadc7db0b70005b9b1ddc0597b11bfdbdea) | MIT | Use its timer and driver boundaries as design references. Keep the existing CyberPi runtime and mBuild transport. |
| [Rocky CyberPi](https://github.com/zakandrewking/rocky/tree/7e7625298251d1e874437ff5e12157eb4f9fd50d/apps/cyberpi) | Apache-2.0 | Use its CyberPi bring-up and recovery report as external evidence. Keep OpenMBot’s serial update and FAT rollback path. |
| [CyberPi Uploader protocol](https://github.com/weare2plus3/cyberpi-uploader/blob/f6855079de758873bfe7311655e9547541140830/src/protocol.ts) | MIT | Reference USB F3 framing and its protocol tests. The observed traffic is for upload mode. Verify live sensor semantics and command expiry independently. |
| [mbot2 RuVector protocol](https://github.com/Hulupeep/mbot_ruvector/blob/c90bb7f6d304484a1bb03e43304bd8765fd42470/crates/mbot-companion/src/protocol.rs) | Unreported | Compare Live Mode framing. File-level permission and derivation need clearance before reuse. |
| [mbot_python protocol](https://github.com/DrorSh/mbot_python/blob/cb914401509ff6bdc90e6e5c50ea78a8f3797698/mbot2/protocol.py) | MIT | Compare Python Live Mode semantics. Its host backend uses Bluetooth and its framing credits another implementation. Confirm USB behavior and resolve derivation before adopting code. |
| [mbuild](https://github.com/ChokunPlayZ/mbuild/tree/8e63d7a741db0a0b0094cc39614ff0f51e8f3d49) | Unreported | Reference peripheral investigations. Build fixtures from authorized captures or documented commands with independent expected results. |

## Native runtime comparison

**openbricks.** Its ESP32 MicroPython build enables NimBLE. A periodic ESP-IDF timer task runs below the Python scheduler, and its serial motor driver addresses SCServo registers. Retain the USB-only Core, UART2 mBuild provider and one-shot ESP-IDF expiry witness. [Board configuration](https://github.com/1e0ng/openbricks/blob/915f7aadc7db0b70005b9b1ddc0597b11bfdbdea/native/boards/openbricks_esp32/mpconfigboard.cmake#L3-L20) · [Timer patch](https://github.com/1e0ng/openbricks/blob/915f7aadc7db0b70005b9b1ddc0597b11bfdbdea/native/patches/esp32-openbricks-hard-tick.patch#L82-L108) · [Motor driver](https://github.com/1e0ng/openbricks/blob/915f7aadc7db0b70005b9b1ddc0597b11bfdbdea/native/user_c_modules/openbricks/st_bus_core.c#L9-L31) · [OpenMBot expiry witness](https://github.com/bjoernellens1/OpenMBot/pull/44)

**Rocky.** Its standalone CyberPi app uses the same A/B application offsets and serves OTA updates over Wi-Fi. Its configuration disables application rollback. Rocky reports a verified full-flash restore and stock boot on its own board. OpenMBot retains its serial update path, with interrupted delivery, rollback and shared FAT persistence verified in QEMU. The OpenMBot stock restore remains open. [Rocky partitions](https://github.com/zakandrewking/rocky/blob/7e7625298251d1e874437ff5e12157eb4f9fd50d/apps/cyberpi/partitions_ota.csv#L1-L15) · [Rocky startup](https://github.com/zakandrewking/rocky/blob/7e7625298251d1e874437ff5e12157eb4f9fd50d/apps/cyberpi/src/main.c#L202-L229) · [Rocky rollback settings](https://github.com/zakandrewking/rocky/blob/7e7625298251d1e874437ff5e12157eb4f9fd50d/apps/cyberpi/sdkconfig.esp32dev#L464-L468) · [Rocky recovery report](https://github.com/zakandrewking/rocky/blob/7e7625298251d1e874437ff5e12157eb4f9fd50d/apps/cyberpi/docs/recovery.md#L27-L37) · [OpenMBot update witness](https://github.com/bjoernellens1/OpenMBot/pull/27)

Rocky’s ES8218E audio source documents a vendor GPL-3 register-sequence derivation. Any reuse of that file needs its own provenance decision. [ES8218E source](https://github.com/zakandrewking/rocky/blob/7e7625298251d1e874437ff5e12157eb4f9fd50d/apps/cyberpi/src/es8218e.c#L1-L7)

## Migration manifest

This decision approves zero imports. The reviewed public references and private bench observations can inform independent work. Record the source, exact revision and files, license, authorization, and required notices before approving any import.

- Firmware and hardware prototypes inform the USB recovery and read-only peripheral tests. Private runtime code, lab-specific scripts, and vendor firmware stay outside the migration.
- Core and autonomy prototypes inform contract and regression-test design. Redistribution permission for the reviewed internal material is unresolved.
- Model and lab assets are outside the first slice. Ownership and permissions must be established before including any later asset.

Keep raw hardware captures private when they contain device identifiers, credentials, or vendor artifacts. Public fixtures need documented provenance, a protocol version, and reproducible expected results.

## Independent protocol evidence

The [F3 envelope fixture](../tests/fixtures/f3-envelope.json) contains synthetic opaque request and reply bodies with independently calculated frame bytes. The envelope places a header checksum and little-endian 16-bit body length after `F3`, then places an eight-bit body sum and `F4` after the body. The pinned CyberPi Uploader and mbot_python references above describe the same envelope. The fixture carries no on-wire version and exercises framing independently of Live Mode commands. The tests reject malformed frames and simulate timeout and disconnect. No donor code or captured payloads are used in this fixture.

The [mBuild battery-voltage fixture](../tests/fixtures/mbuild-battery-voltage.json) records one read-only request and its reply from the powered starter shield on the OpenMBot CyberPi bench. It was captured from the open-firmware MicroPython 1.28.0 console on December 11, 2026. The capture contains the block address, device type, command and the 4.2277 V float returned by the shield (command 0x71, `power_get_battery_voltage`). The shield's percentage command 0x79 read a meaningless 48% on a full pack and is no longer used. The packets use the mBuild Neuron UART envelope with a seven-bit checksum and carry no version field. The [Makeblock Neuron checksum implementation](https://github.com/Makeblock-official/neuron-engine/blob/87517ccb79b9dc39d544f6a9b34024418c6d49e0/lib/driver/checksum.js) is a public MIT-licensed reference for the envelope. The host test independently verifies the captured data and checksum and rejects malformed variants. See [issue #4](https://github.com/bjoernellens1/OpenMBot/issues/4).

The virtual shield reproduces that captured battery exchange. Its encoder packets are synthetic fixtures checked against the firmware driver over QEMU UART2. The driver returned zero on each simulated wheel at rest and −60° and +60° after a one-second simulated turn at π/6 rad/s. Bench console observations established that the physical shield returned positions for both ports. Physical angle scaling and direction still require calibration. See the [public Neuron protocol reference](https://github.com/Makeblock-official/neuron-engine/blob/87517ccb79b9dc39d544f6a9b34024418c6d49e0/README.md) for the seven-bit representation of signed 32-bit values.

The virtual sonar responds to a read-only request observed on UART2 from the OpenMBot CONTROL image running MicroPython 1.28.0 in November QEMU 9.2.2. The harness selects block 1 for subtype `0x630F` and constructs new replies from the simulator. The guest decoded two independently constructed Float32 centimetre values, 42.5 and 128.25. Physical subtype and address assignment remain unverified. [Public Neuron Float32 codec](https://github.com/Makeblock-official/neuron-engine/blob/87517ccb79b9dc39d544f6a9b34024418c6d49e0/lib/protocol/data.js)

The [OpenMBot UART2 provider](../firmware/usb_link/link_shield.py) uses the captured battery request and the emulator-verified encoder and sonar requests already in the OpenMBot smoke fixture. Its parser and sensor decoding are OpenMBot code. The upstream-only MicroPython guest exercises this provider with the public virtual peer, including fragmented, corrupt and missing replies. The firmware in this witness uses virtual UART settings and fixture addresses. [Public guest build](PUBLIC-QEMU-IMAGE.md)

## MAVLink C library

`firmware/core/third_party/mavlink` vendors the upstream generated MAVLink 2 C headers ([mavlink/c_library_v2](https://github.com/mavlink/c_library_v2), common dialect with its minimal and standard includes) unmodified, with the upstream `LICENSE`. The generator is LGPL-3.0, and its generated output is MIT-licensed for products that embed it. The headers report build date 10 December 2026; the exact upstream commit was not recorded when they were imported, so re-vendoring should record it. OpenMBot code using them (`native_mavlink.c`) is MIT. The two private messages in `firmware/core/mavlink/` and `openmbot/mavlink_openmbot.py` are generated by pymavlink mavgen from `firmware/core/mavlink/openmbot.xml` (OpenMBot-authored XML, MIT). See [MAVLink M1](MAVLINK.md).

## Bluepad32 and BTstack (DualShock 4 teleoperation)

The gamepad build (`OPENMBOT_GAMEPAD=1`, [DualShock 4 teleoperation](GAMEPAD.md)) links [Bluepad32](https://gitlab.com/ricardoquesada/bluepad32) (Apache-2.0, commit `d49ff7afb30ea29317d913b1fdea4434515cfe6e`, CHANGELOG 5.0.0-beta1) on [BTstack](https://github.com/bluekitchen/btstack) (submodule commit `9edb5d82ea6ec4466a393415d65030929330acdf`). Neither is vendored in this repository; the build takes a checkout through `OPENMBOT_BLUEPAD32_DIR`. BTstack's BlueKitchen licence is not open source: it permits redistribution and use "solely for personal benefit and not for any commercial purpose", and commercial licensing is by inquiry (contact@bluekitchen-gmbh.com), which is why the code stays out of this MIT repository and out of released images. Treat a gamepad-enabled image as personal, non-commercial use unless a BTstack commercial licence is obtained. Bluepad32's optional patch for DualShock 3 (`external/patches/0001`) weakens L2CAP security and is deliberately not applied. `firmware/core/gamepad/btstack_config` is OpenMBot's own BTstack configuration header (MIT).
