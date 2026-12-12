# Stock F3 read-only contract

Open the stock CyberPi serial port at 115200 baud with 8N1 before calling `open_live_session`. Set a bounded read and write timeout on the port. The helper sends one ONLINE frame and one read-only probe. It requires a SCRIPT response with the probe's 16-bit request ID and the integer value `1`. A failed handshake closes the port. Reopen explicitly for another attempt and use a fresh request ID for each exchange.

| Operation | Reply body limit | Result |
| --- | ---: | --- |
| `open_live_session` | 64 bytes | Ready session |
| `read_firmware_version` | 128 bytes | Dotted numeric version string |
| `read_stock_sensors` | 192 bytes | Forward-positive wheel angles in radians and ultrasonic range in metres |

The sensor sample uses one script call for both encoders and ultrasonic index 1. The right encoder's raw sign is reversed so both wheel angles increase on forward rotation. The sample timestamp records host receipt on a monotonic clock. The ultrasonic result is `None` outside `[3, 300)` cm because the module can also return 300 cm for an out-of-range target. [Makeblock input module API](https://support.makeblock.com/hc/en-us/articles/20072497351063-Input-modules) · [Ultrasonic Sensor 2](https://support.makeblock.com/hc/en-us/articles/24278821629335-Ultrasonic-Sensor-2)

OpenMBot's synthetic serial fixtures verify startup order, reply correlation, fragmented reads, size bounds and sensor conversion. The startup and encoder conventions are based on observed upstream stock behavior. OpenMBot's stock Live Mode emulation and physical USB verification are pending.

## Shared sensor API

`Robot.connect("sim")` and `StockRobot.connect(port, request_id=…)` both provide `read_sensors()`. Both return `SensorSample` with forward-positive wheel angles in radians and optional range in metres. The `simulation` clock domain uses the simulator's acquisition time. The `host_receipt` domain uses the host monotonic clock and provides no device-side acquisition time.

`StockRobot` owns the supplied serial session after connection. Use a fresh readiness request ID when reconnecting and keep the port for exclusive use by the adapter. Every subsequent exchange uses a distinct ID. Exhaustion closes the session before an ID can be reused. A transport failure also closes the session. Reconnect with a newly opened port. The stock adapter provides read-only operations. Its context manager closes the port on exit.
