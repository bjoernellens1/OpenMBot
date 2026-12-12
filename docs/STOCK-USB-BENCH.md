# Stock Live Mode read-only verification

For [G1, issue #3](https://github.com/bjoernellens1/OpenMBot/issues/3), use upstream hardware evidence to establish the F3 commands and verify OpenMBot through stock firmware emulation or reproducible fixtures. Physical OpenMBot testing is deferred.

## What we have verified

- Independently documented upstream robot runs report stock firmware `44.01.013` over CH340 USB at 115200 baud with valid F3 replies, sensor readings and wheel commands. Those observations support the command semantics. USB host-loss expiry remains open.
- Stock firmware `44.01.011` booted on the dual-slot bench. At 115200 baud the smoke probe sent the online frame, then an arithmetic request. The saved response capture has 264 text bytes and zero F3 frames. The baud rate carried boot logs, and Live Mode remained unverified. [Bench record](https://github.com/bjoernellens1/OpenMBot/issues/7#issuecomment-7625931328)
- Disposable copies of the archived stock flash reached the application and repeatedly aborted in Espressif QEMU 9.0.0. With QEMU 9.2.2, the factory image remained in the bootloader during the observation window. The read-only brightness, online and firmware-version sequence produced zero F3 replies in both runs. ESP Emulator 1.5.0 also reset before Live Mode on the tested profiles. [Espressif QEMU](https://github.com/espressif/qemu) · [ESP Emulator](https://github.com/espressif/esp-emulator)
- The default CyberPi autoconnect path checks readiness with a brightness request before sending the online frame. Use that sequence for the read-only request. [Makeblock Python package 0.1.8](https://pypi.org/project/makeblock/0.1.8/)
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
