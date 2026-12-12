# Stock USB read-only bench check

This is the first stock Live Mode witness for [G1, issue #3](https://github.com/bjoernellens1/OpenMBot/issues/3). Use a CyberPi already running stock firmware and a USB data cable. The open-firmware bench stays on its existing firmware.

## What we have verified

- Stock firmware `44.01.011` booted on the dual-slot bench. At 115200 baud the smoke probe sent the online frame, then an arithmetic request. The saved response capture has 264 text bytes and zero F3 frames. The baud rate carried boot logs, and Live Mode remained unverified. [Bench record](https://github.com/bjoernellens1/OpenMBot/issues/7#issuecomment-7625931328)
- The [Makeblock Python package, version 0.1.8](https://pypi.org/project/makeblock/0.1.8/), uses a brightness request to check that the board is ready before the online frame in its default CyberPi autoconnect path. This order differs from both the earlier smoke probe and the Bluetooth reference. Use the vendor USB workflow as the baseline for the first physical check.
- The OpenMBot frame and session tests use synthetic bytes. A Linux pySerial pseudoterminal also passed a fragmented reply, an interrupted request and a fresh session that ignored the old reply. Physical cable recovery remains open.

## First stock witness

1. Connect the stock unit over USB in the [mBlock Python Editor](https://support.makeblock.com/hc/en-us/articles/4411195519511-Python-Programming-on-mBlock-5) and select **Live**. If the editor requests a firmware update, record it as a blocker for this revision.
2. Read the firmware version and ambient brightness using the [CyberPi Python API](https://www.lbotics.at/images/mbot2/files/mBot2_API_cyberpi.pdf#page=29).

   ```python
   import cyberpi

   print(cyberpi.get_firmware_version())
   print(cyberpi.get_bri())
   ```

3. If both reads succeed, record the firmware revision, the USB baud rate if observed, and the two results. When a host-side serial capture is available, retain the raw traffic privately. Record the readiness and mode-entry order, checksum validity and the reply correlation field. Remove device identifiers from anything added to the issue.
4. Replay one independently verified request and reply through the OpenMBot fixture tests. Use the verified sequence to implement the standalone read-only version query and set its reply-body limit from the expected response format. G1 physical acceptance still requires its separate stock sensor and command-expiry witness.
