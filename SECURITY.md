# Security and physical safety

This is early-stage software, not a certified safety system. The first release example is simulation only.

Report vulnerabilities privately through GitHub private vulnerability reporting if enabled; otherwise request a private reporting channel from the repository owner without posting exploit details. Do not disclose secrets, device identifiers or firmware backups in public issues.

Physical motion requires supervised, controlled testing and qualified command expiry/watchdogs. Begin with wheels safely lifted or mechanically constrained; ensure a real stop/power-off path. Never expose unauthenticated remote motion to the public internet. Reconnection must not resume stale motion. Firmware installation requires local backup and verified recovery; unsupported boards must fail closed.

Wi-Fi OTA ([docs/OTA-WIFI.md](docs/OTA-WIFI.md)) and Link over TCP are LAN-only: authenticated and ordered with the pre-shared key, but not encrypted. Never expose ports 7447/7448 to the internet; keep the key file mode 0600. OTA is refused while motion is armed and keeps bootloader rollback until the host confirms the new slot.

There are no supported physical firmware releases yet.

Power-on self-test (docs/SELFTEST.md) is a bounded, automatic, net-zero motion exception: at a real power-on or the first boot after an install (once per power session) and on a signed on-demand command, each wheel moves at most 30 mm/s for 140 ms forward and back, under its own motion owner through the normal authority, with a 150 ms lease. It starts only with the shield and chassis ok, battery >= 3.6 V, the robot level (< 15 deg) and at rest, and no other owner; the IMU and encoders abort it at once if the robot is carried, falls or a wheel runs away. It is on by default and can be switched off (`/selftest.json`, `selftest.configure(motor="off")`). Still keep wheels clear when powering on.
