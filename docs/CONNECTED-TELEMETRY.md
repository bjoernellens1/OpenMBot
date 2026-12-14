# Connected telemetry

The Connected peer publishes read-only mBot2 sensor state and validity transitions. It uses four packet types. Probe and reply establish a fresh peer session and clock bounds. State carries the shared native acquisition snapshot. Event carries the previous and current validity masks. Each peer owns its outbound cadence and accepts only fresh state and events from its confirmed session.

The little-endian v1 header contains version and kind, source and destination session epochs, sequence and a 64-bit microsecond timestamp. State contains four source sequences, four raw values, four millisecond ages and a validity byte in battery, left encoder, right encoder, and sonar order. Raw units are parts per thousand, signed degrees, signed degrees, and millimetres. See the [Core recording trial](../firmware/core/README.md#c6-recording-trial) for the corresponding validity states. The largest state payload including the board adapter's 16-byte authentication tag is 91 bytes.

A probe records local send and receipt times `a0` and `a3` and peer receipt and reply times `b1` and `b2`. Nonnegative link delays bound the peer-minus-local offset between `b2 - a3` and `b1 - a0`. The bound grows from the probe timestamp using a relative drift assumption of 200 ppm and 2 µs for timestamp granularity. Host or board timing qualification must establish a suitable drift bound for the deployed endpoints.

The receiver admits telemetry only while the matching probe proof is current. Probe round trips longer than 250 ms cannot establish proof. The proof expires after 2 seconds and the local session epoch changes. The offset at receipt bounds the sample's elapsed time on the peer clock. The receiver converts that interval to local microseconds using the 200 ppm relative drift bound and rounds outward. This covers samples captured before the latest probe. A telemetry update is stale when the upper age bound could exceed 250 ms. Old epochs and repeated or reordered sequences cannot refresh state.

## Host fault model

`python -m scripts.connected_bench` runs two independent clocks through the actual peer protocol with modeled delay, loss, reordering, duplication, a three-second disconnect and an injected packet from a retired session. Each scheduled source, packet kind and tick gets a stable fault opportunity. The optional Wi-Fi arm adds a modeled airtime charge for the TLS mirror. The model checks that every accepted clock interval and receiver-local packet-age interval includes its simulated value.

| Offered rate per peer | Modeled Wi-Fi airtime | Accepted states | Accepted events | p95 clock interval width | p95 upper age bound |
| --- | --- | ---: | ---: | ---: | ---: |
| 10 Hz | Off | 131 | 35 | 43.02 ms | 44.20 ms |
| 10 Hz | On | 127 | 34 | 40.02 ms | 53.05 ms |
| 20 Hz | Off | 270 | 40 | 43.02 ms | 42.09 ms |
| 20 Hz | On | 258 | 35 | 40.02 ms | 50.14 ms |
| 50 Hz | Off | 676 | 41 | 43.02 ms | 41.22 ms |
| 50 Hz | On | 638 | 37 | 45.02 ms | 50.08 ms |

These are simulated deliveries and bounds. Two-device rates, clock drift, burst handling and radio coexistence need a physical bench.

## ESP32 trial

Follow the [Core build](../firmware/core/README.md#build-and-run), then apply `firmware/core/micropython-v1.29.0-connected.patch` to the patched MicroPython source. Set `OPENMBOT_CONNECTED=1` inside the build environment and pass the project absolute path to `firmware/connected/manifest.py` as `FROZEN_MANIFEST`. Continue using the same two application slots and FAT partition. A board program explicitly starts the Connected peer.

For the supervised two-device trial, configure the station interfaces on channel 6. Give each device the other's unicast address and provision matching pair keys locally. The PMK and LMK must be distinct, nonzero 16-byte values. Use the same keys on both ends and keep them outside the firmware and repository. The adapter requires an encrypted ESP-NOW peer. It also derives an application MAC key from the LMK and verifies a truncated HMAC-SHA256 tag before accepting a packet from that peer address. [ESP-NOW security](https://docs.espressif.com/projects/esp-idf/en/release-v5.5/esp32/api-reference/network/esp_now.html#security) · [MicroPython peer configuration](https://docs.micropython.org/en/v1.29.0/library/espnow.html#espnow.ESPNow.add_peer)

```python
import time
from connected_board import Connected

# station, peer_mac, pmk and lmk come from the bench operator.
node = Connected(station, peer_mac, pmk, lmk, rate=20)
try:
    while True:
        node.step(observe)
        time.sleep_ms(2)
finally:
    node.close()
```

The optional `mirror` argument accepts `TlsMirror.connect((address, port), hostname, ca)` after the station associates on channel 6. Set a valid device clock before TLS setup. The outbound stream verifies the server certificate and name. Each frame has a two-byte little-endian length and one telemetry packet with destination epoch zero. A slow mirror retains only the partially written frame. Native acquisition and local actuation authority stay in Core. [MicroPython TLS verification](https://docs.micropython.org/en/v1.29.0/library/ssl.html#ssl.SSLContext.verify_mode)

### Peer diagnostics

Sample `node.health()` from the same loop that calls `node.step()`. It returns clock offset bounds, processed proof expirations, queued packet and accepted telemetry counts by type, receive decisions, skipped samples, and TLS drops. An expired or missing proof has no clock bounds. `repeated_or_reordered` counts frames rejected by the per-type sequence check. ESP-NOW driver counters are relative to the start of this `Connected` instance, and report completed transmit callbacks, transmit failures, receive packets and receiver buffer drops separately from application validation. [MicroPython ESP-NOW statistics](https://docs.micropython.org/en/v1.29.0/library/espnow.html#espnow.ESPNow.stats)

For the 10, 20 and 50 Hz bench windows, record diagnostics from both paired devices at the start and end of each run, with the TLS mirror off and on. Use the same channel, offer rate and comparable windows when comparing queued packets on one device to accepted states and events on the other. Account for packets in flight at the boundaries and the measured clock-offset bounds. Record the loss of proof during a disconnect and the renewal of valid bounds and admitted telemetry after reconnect. The report carries no peer addresses or keys.

The 1,288,016-byte MicroPython 1.29.0 and ESP-IDF 5.5.6 build passed 128 Link pings, 20 reconnects and acquisition during VM workloads in Espressif QEMU. The [Connected firmware witness](../scripts/qemu_connected_probe.py) verified the frozen peer code, native signed and tampered-message checks, TLS CA loading, and cached sonar with the radio inactive. The 1,278,640-byte ESP-IDF 5.5.4 build also passed the Connected firmware witness. The combined Connected and recorder trial replayed 4,092 retained records and all 32 fault records. A host TLS loopback delivered three telemetry frames and rejected a certificate with a mismatched server name.

The QEMU witness pairs two frozen `Connected` adapters through an in-memory transport inside one guest. Both use the firmware's native HMAC functions and live UART2 acquisition cache. The receiving adapter accepts a 1,500 mm sonar reading, then receives the stale transition during virtual sensor silence. When the sensor resumes at 900 mm, the adapter receives a fresh transition and a newer sonar sequence. Battery and encoder flags stay fresh in the sampled states. The witness checks that a bad tag, a foreign source and a replay leave the accepted telemetry counts unchanged. Its offset interval uses the shared guest clock. ESP-NOW encryption and delivery, independent clock drift and radio coexistence at 10, 20 and 50 Hz remain supervised tests.

The transport outage trial drops packets in both directions until both adapters expire their clock proofs. Accepted telemetry counts stay unchanged during the cut. After delivery resumes, both adapters establish new bounds and receive fresh states. An authenticated state captured before the cut is rejected under the new session.

## Emulated Wi-Fi and firmware TLS

Use the ESP Emulator v1.5.0 executable with a disposable copy of the Connected flash image. The witness creates a test CA, a server certificate, and a loopback TLS receiver for the duration of the run. [Espressif emulator networking](https://github.com/espressif/esp-emulator/blob/v1.5.0/docs/guides/NETWORKING.md)

```sh
python -m scripts.espemu_connected_probe --emulator /path/to/esp-emu \
    --flash /path/to/connected/flash.bin
```

From disarmed Link maintenance, the native driver installed one encrypted ESP-NOW peer on channel 6. Changing channels closed the peer and deactivated ESP-NOW. In a separate phase the station associated with the emulator's channel 1 access point and re-associated between TLS runs. The firmware rejected a mismatched server name and an untrusted CA. With the verified server, it delivered 12, 24, and 60 TLS 1.2 state frames in the 1.2-second 10, 20, and 50 Hz windows, with no scheduler skips or mirror drops. The receiver verified that every state reported the native acquisition cache as unavailable when UART2 had no peer.

For Connected S3, p95 intervals between guest state timestamps were 101.37, 50.32, and 21.21 ms at the three rates. The control task kept ticking with its watchdog healthy in disarmed maintenance during the Wi-Fi run. The prior 5.5.4 Connected build also passed the Wi-Fi and TLS witness at all three rates.

The same 1,297,040-byte Connected S3 image ran in QEMU 9.2.2 with the virtual UART2 peer. It passed 10,000 tagged Link exchanges, 20 reconnects, and the managed-motion and odometry witness. Native message authentication and a valid virtual sonar reading passed in the radio-off check. The recorder saved a 10,288-byte FAT snapshot that matched after cold boot. The inactive-slot update passed bad-digest rejection, a three-block interruption, complete readback, rollback, confirmed reboot and shared FAT consistency. Two-device ESP-NOW delivery and interference with concurrent Wi-Fi still require measurements on a supervised bench.

## Concurrent Link and TLS load

Build the profiled Connected image for each of the [S1–S3 placements](../firmware/core/README.md#p2-task-placement-comparison), with simulated motion and recording enabled. The load witness stages its startup program on a disposable FAT copy using `mcopy` and creates local certificates using OpenSSL.

```sh
python -m scripts.espemu_connected_load --emulator /path/to/esp-emu \
    --flash /path/to/connected/S3/flash.bin --placement S3
```

In normal Link mode, the VM runs the same compute and garbage collection workload at each telemetry rate with the station associated. Each rate has a 1.5-second guest window with the TLS mirror off and another with it on. The host checks tagged PING replies and renews Link sessions during the workload. It uses guest STATUS timestamps before and after each ping to count only exchanges fully inside a window. The report includes host round-trip timing, control-jitter bounds, misses, CPU and heap headroom, and recorder progress. The receiver checks the TLS frame counts and timestamps against the guest's published window.

On ESP Emulator v1.5.0, nine matched ESP-IDF 5.5.6 runs completed 2,487 tagged Link echoes and delivered 1,080 TLS state frames. Each enabled window delivered 15, 30 or 75 frames at its configured rate with zero mirror drops and zero telemetry skips. The recording task reported zero skipped slots and the control task reported zero intervals longer than two periods across the timed windows. At 50 Hz the median per-run Link p95 RTT was 13.55/13.52/13.51 ms for S1/S2/S3 with the mirror off and 14.55/14.47/14.64 ms with it on.

The control task stays disarmed throughout the comparison. This ESP Emulator workload leaves UART2 without a responding peer. The QEMU witness covers the responding shield. Physical placement selection requires on-board workload and stopping measurements.

### Reconnect during native Link operation

After the matched windows, the same witness resets an active TLS connection after the receiver accepts 25 states at 50 Hz. The guest checks that the mirror closes, counts a write failure and releases the pending frame. It disassociates the Wi-Fi station for about 800 ms, associates on the same emulated channel and opens a new authenticated TLS connection with a fresh telemetry epoch.

The host verifies that one native Link session spans the reset and recovery and counts only exchanges whose guest timestamps fall inside the disconnected window. During that window the acquisition scheduler, recorder and disarmed control task must keep running, with zero skipped recording slots or missed control periods. The new TLS stream must carry its own epoch and every state offered in the recovery window. This test exercises a TCP reset and explicit station disassociation in emulation. RF loss, ESP-NOW delivery across a network outage and physical timing remain bench checks.

ESP Emulator v1.5.0 passed three trials per placement on ESP-IDF 5.5.6 (S1, S2 and S3) and three on ESP-IDF 5.5.4 (S3). Each run kept the same Link session and completed 9–14 tagged exchanges during the offline window. The control task advanced by 80–81 ticks with zero missed periods, and the recorder captured 40–41 records with zero skips. Each new stream delivered all 75 states at 50 Hz.

### Slow TLS receiver

Add `--slow-tls-peer` to append a bounded backpressure trial on the loopback TLS stream. The receiver pauses after a fixture frame. The guest prefills the emulator and TCP buffers with marked frames, then switches to the normal 50 Hz state stream. The receiver verifies the priming frames, native state frames and exact drop accounting on the same connection after it resumes reading. The report shows the largest pending application frame and counts native Link exchanges during and after the telemetry drops. It also checks local acquisition, recording and disarmed control progress across the run.
