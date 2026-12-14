# Host check-in

A robot in deep sleep wakes on its RTC timer, joins Wi-Fi and says hello so the host can tell it to stay awake. Wire details are in [MAVLINK.md](MAVLINK.md#check-in); the sleep policy lives in `docs/POWER.md` (power manager branch).

1. Boot after a timer wake: `openmbot_power_checkin_pending()` is true. `native_mavlink.c` waits for a Wi-Fi IP, sends `HEARTBEAT` (STANDBY) and `STATUSTEXT "checkin <boot count> <battery mV>"` to the last ground station stored in RTC memory (`firmware/core/checkin.c`, fallback broadcast `255.255.255.255:14550`).
2. It listens for 3 s. A `COMMAND_LONG` `MAV_CMD_USER_1` (31010, param1 = seconds) or any other peer packet calls `openmbot_power_keep_awake()` (600 s by default); the command is acknowledged with `COMMAND_ACK`.
3. `openmbot_power_checkin_done()` always runs after the window; the power manager then goes back to sleep unless a hold is active.

Host: `python scripts/robot_wake.py --watch` or `--wake 900`. Builds without `OPENMBOT_POWER` compile stubs for the power calls (no check-in, command acknowledged only).
