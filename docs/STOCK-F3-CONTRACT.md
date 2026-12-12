# Stock F3 read-only contract

Run `python -m openmbot --stock-port DEVICE` to read the stock firmware version and one sensor sample. Install the optional adapter with `python -m pip install '.[stock-usb]'`. The CLI uses `StockRobot.connect_usb(DEVICE)` and prints one JSON object. Set `--timeout SECONDS` to change the exchange timeout from its one-second default.

The adapter opens only the named device using 115200 baud, 8N1 and no flow control. It requests inactive RTS and DTR before opening. Some drivers can still toggle those lines when opening. `--boot-wait SECONDS` waits once after opening and before sending the first frame if the board needs time to boot. The initial exchange uses a random 16-bit request ID unless the Python caller supplies one. A transport failure ends the attempt. [pySerial port-open behavior](https://pyserial.readthedocs.io/en/latest/pyserial_api.html#serial.Serial.open)

Open the stock CyberPi serial port at 115200 baud with 8N1 before calling `open_live_session`. Set a bounded read and write timeout on the port. The helper sends one ONLINE frame and one read-only probe. It requires a SCRIPT response with the probe's 16-bit request ID and the integer value `1`. A failed handshake closes the port. Reopen explicitly for another attempt and use a fresh request ID for each exchange.

| Operation | Reply body limit | Result |
| --- | ---: | --- |
| `open_live_session` | 64 bytes | Ready session |
| `read_firmware_version` | 128 bytes | Dotted numeric version string |
| `read_stock_sensors` | 192 bytes | Forward-positive wheel angles in radians and ultrasonic range in metres |

The sensor sample uses one script call for both encoders and ultrasonic index 1. The right encoder's raw sign is reversed so both wheel angles increase on forward rotation. The sample timestamp records host receipt on a monotonic clock. The ultrasonic result is `None` outside `[3, 300)` cm because the module can also return 300 cm for an out-of-range target. [Makeblock input module API](https://support.makeblock.com/hc/en-us/articles/20072497351063-Input-modules) · [Ultrasonic Sensor 2](https://support.makeblock.com/hc/en-us/articles/24278821629335-Ultrasonic-Sensor-2)

OpenMBot's synthetic serial fixtures verify startup order, reply correlation, fragmented reads, size bounds and sensor conversion. The startup and encoder conventions are based on observed upstream stock behavior. Tested emulators stalled or reset before stock Live Mode. Physical OpenMBot USB verification is deferred. [Stock emulator evidence](https://github.com/bjoernellens1/OpenMBot/pull/18)

## Shared sensor API

`Robot.connect("sim")` and `StockRobot.connect(port, request_id=…)` both provide `read_sensors()`. Both return `SensorSample` with forward-positive wheel angles in radians and optional range in metres. The `simulation` clock domain uses the simulator's acquisition time. The `host_receipt` domain uses the host monotonic clock and provides no device-side acquisition time.

`StockRobot` owns the supplied serial session after connection. Use a fresh readiness request ID when reconnecting and keep the port for exclusive use by the adapter. Every subsequent exchange uses a distinct ID. Exhaustion closes the session before an ID can be reused. A transport failure also closes the session. Reconnect with a newly opened port. The stock adapter provides read-only operations. Its context manager closes the port on exit.

## Motion evidence

The upstream stock USB bench observed wheel control and an explicit stop. OpenMBot's [simulated F3 fixtures](https://github.com/bjoernellens1/OpenMBot/pull/31) exercise expiry, stop and disarmed reconnect with a fixture-side policy. A stock motion backend needs an independently expiring device-side command and separate stopping evidence. An uploaded CyberPi program using Upload Mode Broadcast is a candidate. Its first verification would be a read-only echo with stock firmware. [Makeblock Upload Mode guide](https://support.makeblock.com/hc/en-us/articles/13068969262359-Program-CyberPi-with-mBlock-5)
