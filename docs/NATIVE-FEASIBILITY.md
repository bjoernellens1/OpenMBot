# Native CyberPi bench decision

Decision for [issue #7](https://github.com/bjoernellens1/OpenMBot/issues/7). Continue read-only work with the installed MicroPython firmware. Keep managed motion disabled until the physical acceptance checks pass. Use the existing ESP-IDF/MicroPython path for the first native witness. A minimal C module is a feasible fallback if the runtime needs a native integration.

## Evidence on the tested robot

| Check | Result and scope |
| --- | --- |
| Boot and recovery | The live 8 MiB backup matched the device digest before the temporary stock boot. Both images booted. The open image and filesystem matched the baseline after stock boot, and the original selector was restored and verified. Full-image restoration remains untested. |
| Installed resources | ESP32-D0WD silicon revision 1.0, MicroPython 1.28.0 and ESP-IDF 5.4.2. The open image leaves 56,736 bytes in its 2 MiB slot. The idle maintenance console reported 252,695 bytes of free internal heap. Control-load headroom and the exact installed source revision remain open. |
| USB maintenance | At 115200 baud, six reset trials returned 600 of 600 tagged replies across the two chassis power states. The repository bench tool then returned 300 of 300 across three resets with chassis power unrecorded. Some startup captures contained garbled bytes. A clean cable-reconnect series remains open. |
| Read-only mBuild | The powered shield returned battery and both encoder readings. Two address sweeps returned zero valid ultrasonic samples. A response at address 0 decoded as a generic protocol frame. |
| Expiry path | The deployed drive route uses the finite-duration adapter. On the board, the adapter and encoder produced bounded wheel frames through a recording transport. The real shield's expiry and stopping behavior remain unverified. |
| C linkage | The upstream C example linked into an Xtensa ESP32 MicroPython 1.28.0 build with ESP-IDF 5.4.2. ELF symbols confirmed registration and linked code. The build used the generic SPIRAM board configuration and stayed off the robot. |

## Emulated motion and timer evidence

In November QEMU 9.2.2, the installed-style CONTROL guest rejected omitted and zero lifetimes and emitted one timed two-wheel request per valid command. The virtual UART2 observer decoded 8 and 12 RPM with 50 ms and 150 ms lifetimes. No follow-up frame arrived during guest waits beyond either deadline. An explicit stop produced a separate frame. The simulator used the decoded lifetime to stop its virtual wheels. The physical starter shield's deadline enforcement remains open.

The inert C timer witness uses an ESP-IDF task-dispatched one-shot. It records a timestamp and callback count while the MicroPython scheduler is locked and the interpreter task is delayed in C. The timer task and interrupts continue running. This exercises scheduler independence with a memory latch. Physical wheel stopping and target scheduling latency remain separate checks. [ESP-IDF timer dispatch](https://docs.espressif.com/projects/esp-idf/en/v5.4.2/esp32/api-reference/system/esp_timer.html)

Activate ESP-IDF v5.4.2 with esptool available. Set `OPENMBOT` to the absolute path of this checkout and `QEMU` to Espressif's Xtensa QEMU executable. Fetch and build MicroPython v1.28.0 in a disposable directory. [MicroPython C module setup](https://docs.micropython.org/en/v1.28.0/develop/cmodules.html)

```sh
probe_dir=$(mktemp -d /tmp/openmbot-timer.XXXXXX)
git clone --depth 1 --branch v1.28.0 https://github.com/micropython/micropython.git "$probe_dir/source"
test "$(git -C "$probe_dir/source" rev-parse HEAD)" = e0e9fbb17ed6fd06bb76e266ae554784c9c80804
esp32="$probe_dir/source/ports/esp32"
make -C "$probe_dir/source/mpy-cross" -j 6
make -C "$esp32" BOARD=ESP32_GENERIC BOARD_VARIANT=SPIRAM submodules
make -C "$esp32" -j 6 BOARD=ESP32_GENERIC BOARD_VARIANT=SPIRAM \
  USER_C_MODULES="$OPENMBOT/firmware/feasibility/esp_timer_latch/micropython.cmake"
(
  cd "$esp32/build-ESP32_GENERIC-SPIRAM"
  python -m esptool --chip esp32 merge_bin --fill-flash-size 4MB \
    -o "$probe_dir/flash.bin" @flash_args
)
"$QEMU" -nographic -machine esp32 -m 4M -monitor none -serial stdio \
  -drive "file=$probe_dir/flash.bin,if=mtd,format=raw"
```

In the emulated MicroPython console, run:

```python
from native_timer_latch import probe

for deadline_ms, hold_ms in ((20, 120), (50, 150), (80, 180)):
    start, fired, resume, count = probe(deadline_ms, hold_ms)
    assert count == 1 and start + deadline_ms * 1000 <= fired < resume
    print(deadline_ms, fired - start, resume - fired)
```

The last two columns are microseconds from timer start to expiry and from expiry to the end of the C hold. The timer module belongs only to the feasibility build.

On November QEMU 9.2.2, the standalone module ran in a fresh 1,528,704-byte generic ESP32 SPIRAM build. Each timer fired once while the MicroPython scheduler was locked.

| Deadline | Callback after start | Callback before end of C hold |
| ---: | ---: | ---: |
| 20 ms | 20.888 ms | 102.852 ms |
| 50 ms | 50.151 ms | 109.155 ms |
| 80 ms | 80.157 ms | 108.707 ms |

### Command expiry across a virtual Link session

The QEMU-only guest records an active command generation in memory. An ESP-IDF one-shot clears it while the MicroPython scheduler is held. The fixture uses the existing Link frame and session checks. Its test payloads live in the fixture, and the normal Link application stays read-only.

Keep this watchdog checkout and the public Core build checkout separate. Prepare the MicroPython source from the Core revision using its patch and partition table. Keep the recipe's `work` and `idf_image` variables in the same shell and replace its Podman build command with the block below. [Public USB-only Core build recipe](https://github.com/bjoernellens1/OpenMBot/blob/32be9106115482f0d265f13e71df4d1ad037c3c0/docs/PUBLIC-QEMU-IMAGE.md)

```sh
timer_checkout=/absolute/path/to/OpenMBot-watchdog
git -C "$timer_checkout" archive HEAD firmware/feasibility/esp_timer_latch |
  tar -xf - -C "$work"
podman run --rm --userns=keep-id --volume "$work:/work:Z" \
  --workdir /work/source/ports/esp32 "$idf_image" sh -ec '
    make -C ../../mpy-cross -j 6
    make BOARD=ESP32_GENERIC BOARD_VARIANT=SPIRAM submodules
    make -j 6 BOARD=ESP32_GENERIC BOARD_VARIANT=SPIRAM \
      USER_C_MODULES=/work/firmware/feasibility/esp_timer_latch/micropython.cmake
  '
```

Pack the image using the public Core recipe. Fresh matched builds measured 621,840 bytes for Core and 623,344 bytes with the timer fixture, an increase of 1,504 bytes. The effective SDK configuration and partition binaries were byte-identical. From the watchdog checkout, stage the fixture on the FAT volume of a disposable copy.

```sh
scratch=$(mktemp -d /tmp/openmbot-deadline.XXXXXX)
cp /path/to/emulated-flash.bin "$scratch/flash.bin"
mcopy -o -i "$scratch/flash.bin@@0x610000" openmbot/link.py ::link.py
mcopy -o -i "$scratch/flash.bin@@0x610000" firmware/feasibility/virtual_motion/main.py ::main.py
"$QEMU" -nographic -machine esp32 -m 4M -monitor none -nic none \
  -serial "unix:$scratch/uart0.sock,server=on,wait=on" -serial null \
  -serial "unix:$scratch/uart2.sock,server=on,wait=off" \
  -drive "file=$scratch/flash.bin,if=mtd,format=raw"
```

In another terminal, pass the two socket paths to `python -m scripts.qemu_virtual_motion`, with UART0 first. The JSON report checks a 300 ms command across a 420 ms scheduler hold, expiry while the host is detached, and cancellation on explicit stop, fresh HELLO and maintenance. It rejects commands while disarmed, malformed input, a duplicate sequence and a retired session. Both state snapshots bracket the hold inside C. The guest keeps UART2 quiet, and the witness measures a memory latch on the timer task. Physical actuator timing still requires bench evidence.

Five fresh boots in November QEMU 9.2.2 passed all 19 state checks. Each C hold started with an active command and zero expirations and ended idle with one expiration before the scheduler resumed. The measured hold intervals spanned 428.194–428.977 ms. Each detached command added one more expiration. Explicit stop, session replacement and maintenance canceled their active commands without incrementing that count.

The normal Link app on the same compiled image echoed the fixture payloads as ordinary pings. The latch remained idle with zero expirations, and UART2 stayed quiet.

### Virtual wheel output from the native latch

The host can observe the native latch through the local QEMU monitor and project it onto the existing `Robot` model. A nonzero generation drives both virtual wheels at a fixed forward speed. A zero generation stops them. The host samples the actual guest memory word independently of the Link console, so it can observe expiry while a C hold is in progress or after UART0 disconnects. The model's own command deadline is outside the observation window.

Set the QEMU `-monitor` argument to `unix:$scratch/monitor.sock,server=on,wait=off`. Supply `readelf` and the unstripped `micropython.elf` from the exact image build.

```sh
python -m scripts.qemu_virtual_motion "$scratch/uart0.sock" "$scratch/uart2.sock" \
  --monitor "$scratch/monitor.sock" --elf /path/to/micropython.elf
```

In three fresh QEMU runs the projected wheels advanced, then both stopped before the scheduler hold reply. They also stopped while UART0 was detached and stayed stopped through reconnect and an old-session request. Pose and both encoders held steady after each stop. The projected travel was 27.18–27.39 mm during the hold case and 29.11–29.28 mm during the disconnect case. These distances use the model's 0.1 m/s setting and host observation times. UART2 remained quiet.

A separate clean public Core build with the same timer module passed all 19 checks on each of three more QEMU boots. The 300 ms lease expired during the 428.048–428.817 ms C holds while the MicroPython scheduler was still locked. Both projected wheels also stopped during detachment and stayed stopped through reconnect and a retired-session request.

## Physical acceptance still open

- Confirm the ultrasonic module has a working mBuild connection. Record fresh readings at two measured target distances with chassis power on.
- Repeat the USB maintenance check after physical disconnect and reconnect. Record startup output quality and exact reply counts.
- With physical supervision, verify bounded motion and independent stopping after expiry, host stall, disconnect and reconnect. Record actual wheel-stop timing and return to normal open firmware.

Keep raw logs and recovery images local. The [bench issue](https://github.com/bjoernellens1/OpenMBot/issues/7#issuecomment-7625931328) contains the sanitized evidence and limitations.
