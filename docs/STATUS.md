# Visibility: what runs, what failed

The robot shows what is starting and every error, without USB.

## Boot list

While `main.py` starts services, the LCD shows a list (`status_display.render_boot`, data from `visibility.boot_model()`):
WIFI (`OK 10.42.0.230`, `XX no connection`, `WN no wifi.json`), LINK TCP, MAVLINK, SHIELD (`WN chassis off`), POST
(`.. imu 3/14`, `OK 14/14`, `XX thread failed`). The list owns the screen until `main.py` calls `visibility.boot_finish()`
(at most 120 s); the self-test screen takes over while a POST run is active.

## After boot

The normal status screen keeps a footer line (1x text, bottom): the services as five coloured letters
(W L M S P: green ok, amber warning, red failed, grey not up yet) or, while there is an unacknowledged error younger than
60 s, the error text in red (scrolling when longer than 16 characters). `visibility.ack()` dismisses it.

## Event ring

`visibility.error(where, exc)` and `visibility.service(...)` print to the console, append to the native ring
(`native_core.event(severity, text)`, 16 entries, `event_ring.c`) and send STATUSTEXT (severity 3 error, 4 warning, 6
info). `native_core.errors()` / `health()['errors']` return the last 8 errors and warnings as `(ms, severity, text)`.
The MAVLink task replays the ring when a peer appears. `python3 scripts/robot_log.py ROBOT_HOST` prints it live.

## Rules

`main_wifi.py` has no `except Exception: pass`: a failed import or service start is recorded (`tests/test_visibility.py`
checks it statically). The boot POST is synchronous; re-runs are polled by the display loop.

Files to install on the robot: `status_display.py`, `visibility.py`, `selftest.py`, and `main_wifi.py` as `/main.py`.
