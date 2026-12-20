# Host check-in

A robot in deep sleep wakes on its RTC timer, joins Wi-Fi and says hello so the host can tell it to stay awake. Wire details are in [MAVLINK.md](MAVLINK.md#check-in); the sleep policy lives in `docs/POWER.md` (power manager branch).

1. Boot after a timer wake: `openmbot_power_checkin_pending()` is true. `native_mavlink.c` waits for a Wi-Fi IP, sends `HEARTBEAT` (STANDBY) and `STATUSTEXT "checkin <boot count> <battery mV>"` to the last ground station stored in RTC memory (`firmware/core/checkin.c`, fallback broadcast `255.255.255.255:14550`).
2. It listens for 3 s. A `COMMAND_LONG` `MAV_CMD_USER_1` (31010, param1 = seconds) or any other peer packet calls `openmbot_power_keep_awake()` (600 s by default); the command is acknowledged with `COMMAND_ACK`.
3. `openmbot_power_checkin_done()` always runs after the window; the power manager then goes back to sleep unless a hold is active.

In the dashboard, select **Robot** mode and choose **Wake robot** in the Backend card. The dashboard keeps trying the existing MAVLink connection for up to 90 seconds and reports an acknowledgement when its 45-second stay-awake request is accepted. A robot already in deep sleep responds after its next RTC wake and Wi-Fi join. The default check-in interval is 60 seconds, or 600 seconds on a low battery. Wake requests leave motor authority unchanged.

For a standalone listener, use `python scripts/robot_wake.py --watch` or `--wake 900`. Leave the dashboard in Simulator mode for this test. The listener must bind the UDP port remembered by the robot, or port 14550 when the robot has no remembered peer. Builds without `OPENMBOT_POWER` acknowledge the command through a stub and do not perform RTC check-ins.

Before a planned deep sleep or Wi-Fi shutdown, the robot posts a MAVLink `STATUSTEXT` starting with `goodbye`. Deep sleep includes the configured check-in delay. The dashboard keeps the last notice visible during the outage. The notice is best-effort while the radio can still transmit.
