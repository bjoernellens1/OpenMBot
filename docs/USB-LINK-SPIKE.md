# OpenMBot Link USB spike

The #7 witness boots a read-only MicroPython application from a disposable QEMU image. It uses binary UART0 during normal script execution and exposes firmware version, an echo, and runtime status. The prototype allows a local USB client to return to the maintenance console. It contains no motion commands or physical installer.

## Wire format

Each frame is a zero delimiter, a COBS block, and another zero delimiter. The decoded bytes are the header, up to 32 bytes of payload, and a little-endian CRC-32 of the header and payload. The header is 14 bytes.

| Offset | Size | Field |
| --- | --- | --- |
| 0 | 1 | Protocol version, currently 1 |
| 1 | 1 | Operation, with bit 7 set for replies |
| 2 | 8 | Session token |
| 10 | 4 | Little-endian request sequence |

| Request | Operation | Payload | Reply payload |
| --- | --- | --- | --- |
| `HELLO` | 1 | Empty, using an all-zero session | Three MicroPython version bytes. A fourth byte advertises battery support in bit 0 when a provider is present. |
| `PING` | 2 | Up to 32 bytes | Same bytes |
| `STATUS` | 3 | Empty | 32-bit MicroPython ticks in milliseconds and 32-bit free MicroPython GC heap in bytes, both little-endian |
| `MAINTENANCE` | 4 | Empty | Empty, followed by the friendly REPL |
| `READ_STATE` | 5 | Empty | 32-bit little-endian receipt ticks, validity byte, battery percent byte. Available when `HELLO` advertises battery support. |

`HELLO` makes a new session and echoes the sequence chosen by the client. A client starts with an unused hello sequence and checks the reply operation and sequence. Later replies must also match the current session. Requests within each session use increasing nonzero sequences. Negotiate a fresh session before sequence wrap or after reconnect. The device discards malformed frames, unsupported operations, and requests from stale sessions or sequences. Send requests one at a time. Tick values wrap at the MicroPython port's tick period.

The token correlates requests and CRC-32 detects accidental wire corruption. Neither authenticates callers. Use this prototype only on an explicitly enabled local console. The standalone script owns binary stdin and stdout until it returns to maintenance, where it restores Ctrl-C handling. On initial boot it emits four empty delimiters after disabling Ctrl-C capture. A fresh-boot test waits for this signal before sending binary input. On a reconnect to a running application, use a fresh `HELLO`. [MicroPython keyboard interrupt control](https://docs.micropython.org/en/v1.28.0/library/micropython.html#micropython.kbd_intr) · [MicroPython CRC-32](https://docs.micropython.org/en/v1.28.0/library/binascii.html#binascii.crc32)

For battery reads, validity 1 means a matching mBuild response with a percentage from 0 to 100. Validity 0 carries a zero placeholder and the probe reports `null`. That keeps an unavailable sample distinct from a measured 0%. Receipt ticks use the firmware clock. The mBuild reply carries neither a sensor timestamp nor a request sequence.

## Emulated application boot

Use a private, locally built 8 MiB CONTROL flash image with the prepared FAT volume at offset `0x610000`. From the checkout, use `mcopy` to place the codec and startup application in a disposable copy.

```sh
probe_dir=$(mktemp -d /tmp/openmbot-link.XXXXXX)
cp /path/to/emulated-flash.bin "$probe_dir/flash.bin"
mcopy -i "$probe_dir/flash.bin@@0x610000" openmbot/link.py ::link.py
mcopy -i "$probe_dir/flash.bin@@0x610000" firmware/usb_link/main.py ::main.py
printf '%s\n' "$probe_dir/uart.sock"
/path/to/qemu-system-xtensa -nographic -machine esp32 -m 4M -monitor none \
  -serial "unix:$probe_dir/uart.sock,server=on,wait=on" -serial null \
  -drive "file=$probe_dir/flash.bin,if=mtd,format=raw"
```

In another terminal, pass the printed socket path to `python -m scripts.probe_link_qemu /path/to/uart.sock`. The probe waits through startup. It reports 10,000 correlated pings, all 256 payload byte values, recovery from malformed and stale frames, GC heap snapshots, wall-clock latency and Ctrl-C restoration. Use `--rounds 64` for a shorter traffic check. Stop QEMU when the probe exits.

The probe also closes and reopens the UART0 socket 20 times, alternating between a partial request and a complete request with an unread reply. Each new connection sends a fresh `HELLO`, skips any unrelated responses, sends a request from the old session, and then checks that the current session returns status with advancing firmware ticks. The reported recovery time runs from closing the old connection through receipt of that status. Use `--reconnects 0` to skip this step.

The November 2026 QEMU 9.2.2 build reproduced the run with MicroPython 1.28.0 at 4 MiB PSRAM. All 10,000 pings and 20 UART0 reconnects passed. Ping RTT p50/p95/p99 was 10.00/10.71/11.03 ms. Median reconnect recovery was 21.39 ms. Free MicroPython GC heap was 4,168,752 bytes before traffic and 4,139,968 bytes afterward. [QEMU build](https://github.com/espressif/qemu/releases/tag/esp-develop-9.2.2-20261109)

To enable the battery check, copy `firmware/usb_link/link_battery.py` to `::link_battery.py` on the same virtual FAT volume before startup. The provider calls the mBuild driver APIs already in the locally built CONTROL image. Add `-serial "unix:$probe_dir/mbuild.sock,server=on,wait=off"` after `-serial null`. Start the UART2 peer with connection retries and run the host probe. QEMU opens the UART2 socket after the host connects to UART0. The host checks the capability and includes the resulting battery sample in its JSON output. The provider owns UART2 for this standalone witness.

The test uses MicroPython startup to execute the application. Physical USB reconnect, operation alongside the existing hotspot runtime, and physical resource and latency measurements remain open.
