# Connected telemetry

The Connected peer publishes read-only mBot2 sensor state and validity transitions. It uses four packet types. Probe and reply establish a fresh peer session and clock bounds. State carries the shared native acquisition snapshot. Event carries the previous and current validity masks. Each peer owns its outbound cadence and accepts only fresh state and events from its confirmed session.

The little-endian v1 header contains version and kind, source and destination session epochs, sequence and a 64-bit microsecond timestamp. State contains four source sequences, four raw values, four millisecond ages and a validity byte in battery, left encoder, right encoder, and sonar order. Raw units are parts per thousand, signed degrees, signed degrees, and millimetres. Each sensor uses two validity bits for unavailable, fresh, stale, or no echo. The largest state payload including the board adapter's 16-byte authentication tag is 91 bytes.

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
