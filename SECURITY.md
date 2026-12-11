# Security and physical safety

This is early-stage software, not a certified safety system. The first release example is simulation only.

Report vulnerabilities privately through GitHub private vulnerability reporting if enabled; otherwise request a private reporting channel from the repository owner without posting exploit details. Do not disclose secrets, device identifiers or firmware backups in public issues.

Physical motion requires supervised, controlled testing and qualified command expiry/watchdogs. Begin with wheels safely lifted or mechanically constrained; ensure a real stop/power-off path. Never expose unauthenticated remote motion to the public internet. Reconnection must not resume stale motion. Firmware installation requires local backup and verified recovery; unsupported boards must fail closed.

There are no supported physical firmware releases yet.
