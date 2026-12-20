# Fast USB firmware install (OTA over the CH340 port)

`scripts/usb_install.py` installs a MicroPython firmware image over USB into the
inactive OTA slot, reboots, confirms the candidate, and optionally copies data
files — all in **one serial session**. Opening the CH340 port resets the board,
so a second connection would land on a running robot instead of the maintenance
REPL; that constraint is why install, reboot and confirm share a session.

## Usage

```
python scripts/usb_install.py --device /dev/ttyUSB0 [--image micropython.bin]
    [--files local=/remote ...] [--baud 921600] [--no-confirm]
```

- `--image` — firmware `.bin` to install (default `micropython.bin`).
- `--files` — `local=/remote` pairs copied into LittleFS after the image is
  confirmed; each file streams to `/name.tmp` and is `os.rename`d into place.
- `--baud` — one of `230400 460800 921600`. After entering Link maintenance the
  script runs `native_core.maint_baud(rate)` on the robot, switches the host
  port to the same baud, and verifies with a short echo. Any failure restores
  115200 on both sides. 115200 is restored again before the reboot.
- `--no-confirm` — skip `mark_app_valid_cancel_rollback`; the next boot will
  then roll back to the previous slot (useful for trial installs).

Requires pySerial (`python -m pip install '.[stock-usb]'`).

## What changed vs the old staged path

| | old (reference) | new |
|---|---|---|
| transfer | base64 text chunks staged in `/update.bin` on LittleFS, then flashed from the file | binary raw-paste chunks streamed straight into the inactive partition with `writeblocks` |
| overhead | every byte crosses the wire as base64 (+33%) and is written to flash twice | one wire pass, one flash pass, no staging file |
| integrity | per-chunk crc32 plus a full-file sha256 readback before `set_boot` | per-chunk crc32 with NAK resend (max 5) plus a running on-robot sha256 compared with the host digest before `set_boot` |
| baud | 115200 only | optional `native_core.maint_baud` raise to 921600 |

The Link MAINTENANCE entry is unchanged from the reference:
`wait_for(STARTUP_DELIMITERS)` → `hello(resync=True)` → `LinkClient.enter_maintenance()`: retry
`MAINTENANCE` with backoff (not-ready reply or no reply) for up to 20 s, then wait for `>>> `, sending
Ctrl-C while a still-running `main.py` (self-test, Wi-Fi join) holds the VM.

## Transfer protocol

The host enters raw paste (`\x05A\x01`, expecting `R\x01` + a 2-byte
little-endian window size, honouring `\x01` flow control) and pastes a small
receiver program once. The receiver reads 4096-byte blocks from
`sys.stdin.buffer`, each framed with a little-endian `length + crc32` header,
writes them to the target partition (or a `.tmp` file), keeps a running
`hashlib.sha256`, and replies one byte per chunk: ACK `0x06` or NAK `0x15`
(the host resends on NAK, up to 5 times). The final block is padded with
`0xFF`; a length-0 frame ends the stream and the receiver prints
`ROBOTDONE <sha256>`. If the firmware does not answer the raw-paste probe with
`R\x01`, the script falls back to the reference base64 + crc32 staging path.

## Expected speed

- 115200 baud, binary framing: ~10 KB/s.
- 921600 baud: ~80 KB/s (a ~1 MiB image in well under a minute).

## Safety

Confirm-or-rollback is unchanged: the bootloader boots the candidate once
unconfirmed; the script confirms with
`esp32.Partition.mark_app_valid_cancel_rollback()` after the reboot and prints
the running partition. A digest mismatch aborts **before** `set_boot`, so a
corrupt transfer can never select the new slot, and a power cut before
confirmation still rolls back to the previous firmware.