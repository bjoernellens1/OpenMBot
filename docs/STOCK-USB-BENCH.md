# Stock Live Mode read-only verification

For [G1, issue #3](https://github.com/bjoernellens1/OpenMBot/issues/3), use upstream hardware evidence to establish the F3 commands and verify OpenMBot through stock firmware emulation or reproducible fixtures. Physical OpenMBot testing is deferred.

## What we have verified

- Independently documented upstream robot runs report stock firmware `44.01.013` over CH340 USB at 115200 baud with valid F3 replies, sensor readings and wheel commands. Those observations support the command semantics. USB host-loss expiry remains open.
- Stock firmware `44.01.011` booted on the dual-slot bench. At 115200 baud the smoke probe sent the online frame, then an arithmetic request. The saved response capture has 264 text bytes and zero F3 frames. The baud rate carried boot logs, and Live Mode remained unverified. [Bench record](https://github.com/bjoernellens1/OpenMBot/issues/7#issuecomment-7625931328)
- Disposable stock flash copies reached the application and repeatedly aborted in Espressif QEMU 9.0.0. The April and November 2026 builds of QEMU 9.2.2 stayed in the bootloader. The November retry with 4 MiB PSRAM recorded 350 UART bytes over a 30-second boot observation and the subsequent probe, with zero valid F3 replies. ESP Emulator 1.5.0 also reset before Live Mode on the tested profiles. [November Espressif QEMU release](https://github.com/espressif/qemu/releases/tag/esp-develop-9.2.2-20261109) · [ESP Emulator](https://github.com/espressif/esp-emulator)
- A CPU snapshot on the November build located the stall in a second-stage bootloader poll of the UART0 transmit status register. The transmit FIFO reported 47 bytes queued. With UART0 backed by a regular file, a separate 30-second boot run still produced 350 bytes and stopped before the stock application. [ESP32 UART registers](https://documentation.espressif.com/esp32_technical_reference_manual_en.pdf#page=331)
- Starting with a disconnected UART0 socket (`server=on,wait=off`) let the unmodified stock OTA application execute. The UART model drains the transmit FIFO while disconnected. Both cores reached the application's IRAM segment, and a guest-memory sample matched slot 0 of the private stock archive. After attaching, the receive FIFO retained all 64 bytes sent across ONLINE, readiness and version requests. The RX-full interrupt status stayed pending, and the guest emitted zero bytes. Stock Live Mode remains unavailable in this setup. [QEMU UART model](https://github.com/espressif/qemu/blob/esp-develop-9.2.2-20261109/hw/char/esp32_uart.c#L242-L268)
- A follow-up trace saw UART0 RX-full assert interrupt-matrix source 34. Both stock CPU mappings for that source remained on line 6, which QEMU treats as disconnected. On the same emulator with the same late-attach setup, the open CONTROL guest routed source 34 to CPU1 line 2, drained the receive FIFO and returned the expected reply to a console query. The stock startup step that leaves the mapping disconnected remains unknown. [QEMU interrupt matrix](https://github.com/espressif/qemu/blob/esp-develop-9.2.2-20261109/hw/xtensa/esp32_intc.c#L42-L83)
- QEMU's `memory_region_ops_write` trace narrowed the startup difference. In both guests CPU0 first mapped UART0 to line 5, then wrote line 6 to both CPU mappings during an interrupt-table clear. The open guest subsequently registered UART0 on CPU1 line 2. The stock guest made no further UART0 mapping write in the three-second window, including one second after attachment. What prevents stock from registering the route in that window remains open. [QEMU MMIO trace event](https://github.com/espressif/qemu/blob/esp-develop-9.2.2-20261109/system/trace-events#L15-L18)
- The November QEMU build booted the open MicroPython 1.28.0 image in a separate control run. Its guest driver completed the virtual UART2 battery and encoder checks, including rejection of a corrupt battery reply. [Virtual starter shield witness](https://github.com/bjoernellens1/OpenMBot/pull/22)
- The Makeblock autoconnect baseline requests brightness before sending the online frame. The observed upstream standalone USB sequence sent ONLINE first, then checked for a correlated response to the read-only `1` probe. The OpenMBot stock adapter follows that standalone sequence. [Makeblock Python package 0.1.8](https://pypi.org/project/makeblock/0.1.8/) · [OpenMBot stock startup](https://github.com/bjoernellens1/OpenMBot/pull/29)
- The OpenMBot frame and session tests use synthetic bytes. A Linux pySerial pseudoterminal also passed a fragmented reply, an interrupted request and a fresh session that ignored the old reply. Physical cable recovery remains open.

## Software witness

1. Boot a disposable copy of the archived stock flash image in the emulator and attempt the read-only readiness and Live Mode sequence on virtual serial. Keep flash copies and raw traffic private.
2. Record the firmware and emulator versions, readiness and mode-entry order, checksum validity and reply correlation. Decode one verified firmware-version or brightness reply and use its expected response format to set the reply-body limit.
3. If stock Live Mode remains unavailable in emulation, record the blocker and verify the same OpenMBot request, reply correlation and size limit against a reproducible fixture grounded in the upstream observations. Label the fixture evidence in the resulting test report.

## Deferred physical witness

1. Connect the stock unit over USB in the [mBlock Python Editor](https://support.makeblock.com/hc/en-us/articles/4411195519511-Python-Programming-on-mBlock-5) and select **Live**. If the editor requests a firmware update, record it as a blocker for this revision.
2. Read the firmware version and ambient brightness using the [CyberPi Python API](https://www.lbotics.at/images/mbot2/files/mBot2_API_cyberpi.pdf#page=29).

   ```python
   import cyberpi

   print(cyberpi.get_firmware_version())
   print(cyberpi.get_bri())
   ```

3. If both reads succeed, record the firmware revision, the USB baud rate if observed, and the two results. When a host-side serial capture is available, retain the raw traffic privately. Record the readiness and mode-entry order, checksum validity and the reply correlation field. Remove device identifiers from anything added to the issue.
4. Replay one independently verified request and reply through the OpenMBot fixture tests. Qualifying physical motion also requires independent device-side expiry and wheel stop checks on the stock backend.

## Standard mBot2 kit

The stock F3 bench scope uses the mBot2 Shield, both encoder motors, Ultrasonic Sensor 2 and Quad RGB from the standard kit. Use a confirmed stock CyberPi with chassis power and cable configuration recorded in each trial. Record firmware version, observations, and sanitized command results for the required [physical trials](../ROADMAP.md#deferred-hardware-qualification). [Makeblock kit parts list](https://support.makeblock.com/hc/en-us/articles/1500006253942-Assemble-mBot-Neo-mBot2)

| Component | Available F3 evidence | Physical check pending |
| --- | --- | --- |
| Shield and both encoders | Upstream stock encoder observations and OpenMBot fixtures | Establish both ports respond and match independent wheel position and direction observations on the approved bench. Record stationary readings and repeat after USB reconnect. |
| Ultrasonic Sensor 2 | OpenMBot range conversion and out-of-range fixtures | Compare returned range against two measured distances and confirm missing-echo handling. |
| Quad RGB | Synthetic USB replies for all four reflectance channels | Compare `L2`, `L1`, `R1` and `R2` on distinct reference surfaces. Repeat after USB reconnect. |
| Motor and sensor outputs | Upstream stock wheel commands | Qualify outputs in an approved test, including independent expiry and stopping checks before stock motion support. |

Use the [stock USB CLI](STOCK-F3-CONTRACT.md) to record the encoder and range sample and the separate Quad RGB probe. A successful JSON response establishes data shape. Physical input changes and independently observed output behavior establish compatibility with the tested hardware and operations. Optional mBuild modules and any additional operations need their own evidence.
