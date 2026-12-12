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
| `HELLO` | 1 | Empty, using an all-zero session | Three MicroPython version bytes |
| `PING` | 2 | Up to 32 bytes | Same bytes |
| `STATUS` | 3 | Empty | 32-bit MicroPython ticks in milliseconds and 32-bit free MicroPython GC heap in bytes, both little-endian |
| `MAINTENANCE` | 4 | Empty | Empty, followed by the friendly REPL |

`HELLO` makes a new session and echoes the sequence chosen by the client. A client starts with an unused hello sequence and checks the reply operation and sequence. Later replies must also match the current session. Requests within each session use increasing nonzero sequences. Negotiate a fresh session before sequence wrap or after reconnect. The device discards malformed frames, unsupported operations, and requests from stale sessions or sequences. Send requests one at a time. Tick values wrap at the MicroPython port's tick period.

The token correlates requests and CRC-32 detects accidental wire corruption. Neither authenticates callers. Use this prototype only on an explicitly enabled local console. The standalone script owns binary stdin and stdout until it returns to maintenance, where it restores Ctrl-C handling. On initial boot it emits four empty delimiters after disabling Ctrl-C capture. A fresh-boot test waits for this signal before sending binary input. On a reconnect to a running application, use a fresh `HELLO`. [MicroPython keyboard interrupt control](https://docs.micropython.org/en/v1.28.0/library/micropython.html#micropython.kbd_intr) · [MicroPython CRC-32](https://docs.micropython.org/en/v1.28.0/library/binascii.html#binascii.crc32)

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

The test uses MicroPython startup to execute the application. Physical USB reconnect, operation alongside the existing hotspot runtime, and physical resource and latency measurements remain open.

## Wire-format comparison

The benchmark runs the same session handling code and read-only PING and STATUS workloads with different framing on fresh copies of the same CONTROL image. The test-only JSON codec sends a compact array with base64 session and payload fields, decimal numeric fields, a CRC-32 and a newline terminator. It bounds received lines to 96 bytes. The harness switches encoders and decoders for that trial and leaves the production codec and source image alone. [MicroPython JSON support](https://docs.micropython.org/en/v1.28.0/library/json.html)

```sh
python -m scripts.benchmark_link_wire --qemu /path/to/qemu-system-xtensa --flash /path/to/emulated-flash.bin
```

By default the harness alternates order over three pairs of fresh boots and uses 256 timed exchanges per workload and boot. Each boot checks rejection of a corrupted frame and a replay before timing. The JSON report records total wire bytes in each direction, emulated wall-clock RTT percentiles and two free-GC-heap snapshots. Use `--pairs 1 --samples 8` for a short smoke check. The heap snapshots reflect the loaded codecs and outstanding allocations. The same application binary is used in each trial.

On Espressif QEMU 9.0.0 with MicroPython 1.28.0, all 4,608 timed exchanges passed. Wire sizes are the mean combined bytes of one request and its reply. The p99 values are medians of the three per-boot p99 measurements.

| Workload | COBS bytes | JSON bytes | COBS p99 RTT | JSON p99 RTT |
| --- | ---: | ---: | ---: | ---: |
| PING with 4 bytes | 50.00 | 94.69 | 10.92 ms | 10.95 ms |
| PING with 32 bytes | 106.00 | 167.53 | 11.63 ms | 11.57 ms |
| STATUS | 50.00 | 91.49 | 10.96 ms | 11.18 ms |

COBS used 37–47% fewer wire bytes. The emulated median RTT was about 10 ms for all workloads. These runs measure the QEMU UART path. Physical USB latency, baud-rate effects and peak heap use remain open.
