# Wi-Fi OTA (v1)

Fast update of the robot's MicroPython image over the LAN. LAN-only, PSK-authenticated, **not
encrypted**; never expose port 7448 to the internet. The image streams straight into the inactive
OTA partition (`ota_0`/`ota_1`), so no LittleFS copy and no USB is involved.

    python scripts/ota_wifi.py out/micropython.bin --host 10.42.0.230 --key ~/.config/openmbot/link.key

The script uploads, waits for the reboot, reconnects, confirms the new slot, and prints throughput
and total time. It needs a firmware whose `/main.py` calls `native_core.link_tcp_start(7447, key, 7448)`
(`firmware/core/main_wifi.py`); the first such install still happens over USB. Pushing Python files
(`status_display.py`, ...) over Wi-Fi is not part of v1: they still go over USB.

## Protocol

TCP port 7448 (set by the third argument of `link_tcp_start`; absent or 0 disables it). It reuses the
Link TCP handshake and session key unchanged ([LINK-TCP.md](LINK-TCP.md)), so a bad key is closed
without a reply. An OTA connection never evicts the Link TCP session. One OTA connection is active
(a new authenticated one replaces the old).

Records (after the handshake), both directions:

`len` (uint16 LE, 1..1025) ‖ `payload` ‖ `tag` (8 bytes)

`tag = HMAC(SK, dir ‖ ctr ‖ len ‖ payload)[:8]`, `dir` = `0x03` client to server, `0x04` server to
client, `ctr` a little-endian uint32 per-direction counter from 0. Any bad tag, length or counter
closes the connection (`dir` differs from the Link records, so streams cannot be replayed across the
two services). Client payload `op ‖ args`:

| op | args | effect |
|---|---|---|
| `0x01` BEGIN | size uint32 LE, SHA-256 (32 bytes) | refuse if motion is armed/driving or maintenance is active; block motion; `esp_ota_begin` on `esp_ota_get_next_update_partition` |
| `0x02` DATA | up to 1024 bytes | `esp_ota_write` and running SHA-256; no reply |
| `0x03` END | none | size and SHA-256 must match, then `esp_ota_end`, `esp_ota_set_boot_partition`, reply, reboot after 1.5 s |
| `0x10` CONFIRM | none | `esp_ota_mark_app_valid_cancel_rollback` |
| `0x11` STATE | none | reply extra: pending-verify byte, running partition label |

Server replies carry `status` (0 OK; 1 bad request, 2 armed or maintenance, 3 size, 4 flash, 5 hash,
6 unexpected op, 7 timeout) then optional data. Every error replies, runs `esp_ota_abort`, releases the
motion block and closes; the robot stays on its current slot. Idle limits: 10 s while streaming, 30 s
otherwise.

## Safety

- The physical Connected profile exposes read-only Link. When built with the motion fixture, OTA reserves the motion authority only if its lease is idle. Both profiles exclude concurrent USB maintenance while a Wi-Fi update is pending.
- Rollback stays enabled: the new image is pending-verify. The host confirms it only after
  reconnecting over Wi-Fi to the new image; if it never does, the next reset rolls back to the old
  slot, exactly like the USB path. `native_core.ota_state()` returns `(running_label, pending_verify)`.
- Per [SECURITY.md](../SECURITY.md): a verified backup is still required before any destructive
  layout change; this path never touches the partition table, bootloader or LittleFS.

## Validation scope

The protocol tests exercise the host upload, acknowledgement, confirmation and error path. A firmware build verifies integration with ESP-IDF. Installing and confirming the Connected image on the physical board is a separate qualification step.
