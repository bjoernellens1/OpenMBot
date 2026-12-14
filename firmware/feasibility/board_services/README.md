# C8 board-services trial

This standalone ESP32 witness exercises C8 prerequisites on disposable emulated flash. It builds the display transport and ambient-light wake program, checks the pin map, and tests any Himem capacity the guest exposes. The default build keeps LCD, audio, and ULP execution inactive. Its partition table belongs to the standalone test. The OpenMBot Core and Connected layouts retain their shared FAT volume.

## Display and audio

The LCD partial-write prototype takes a packed big-endian RGB565 rectangle in a 128 × 128 display. It validates the rectangle and exact byte count before sending anything. The column and row origins are 3 and 2, as used by the vendor's window routine. The 2 KiB internal DMA staging buffer is reused across aligned transfers. A final short transfer sends only its pixels. The board adapter sets D/C through AW9523B P1.4 in task context before each SPI transaction and preserves the other expander outputs. A supervised caller supplies exclusive access to an initialized display and its expander port. The trial SPI opener configures an internally DMA-enabled, write-only SPI2 bus on MOSI 2, SCLK 4, and CS 12. [Makeblock display wiring](https://github.com/Makeblock-official/CyberPi-Library-for-Arduino/blob/8572c2721f5c34dc7e97d9a59f6f971cd27f0394/lib/cyberpi/src/lcd/lcd.h#L115-L140) · [Makeblock window routine](https://github.com/Makeblock-official/CyberPi-Library-for-Arduino/blob/8572c2721f5c34dc7e97d9a59f6f971cd27f0394/lib/cyberpi/src/lcd/lcd.c#L633-L654) · [ESP-IDF SPI DMA](https://docs.espressif.com/projects/esp-idf/en/release-v5.5/esp32/api-reference/peripherals/spi_master.html)

The vendor microphone path uses I²S1 with clock on GPIO13, word select on GPIO14, data input on GPIO35, and the codec clock routed through GPIO0. Playback uses the ESP32's DAC on GPIO26 and an amplifier enable on AW9523B P1.3. GPIO26 also serves as MISO for the display assembly's font ROM. The write-only LCD path leaves it available for audio. The witness verifies the compiled pin map. Codec startup, sampling and speaker output still need board observations. [Makeblock audio configuration](https://github.com/Makeblock-official/CyberPi-Library-for-Arduino/blob/8572c2721f5c34dc7e97d9a59f6f971cd27f0394/lib/cyberpi/src/cyberpi.cpp#L338-L465) · [ESP32 pin reference](https://docs.espressif.com/projects/esp-idf/en/release-v5.5/esp32/api-reference/peripherals/gpio.html)

## Memory and wake diagnostics

Himem reserves one 32 KiB mapping window. The probe verifies a pattern across a full bank after unmapping and remapping it, then verifies release. When the allocator exposes two banks, it writes different patterns to both and verifies that the mappings retain distinct contents. This scratch allocation is separate from the LCD DMA buffer. [ESP-IDF Himem](https://docs.espressif.com/projects/esp-idf/en/release-v5.5/esp32/api-reference/system/himem.html)

GPIO33 is the ambient-light input on ADC1 channel 5. The ULP program samples it via ADC mux 6, increments a 16-bit RTC-memory heartbeat, and tracks consecutive samples at or above the configured threshold. An armed probe requests wake after three matching samples and a ready indication from the RTC controller. Its default arm value is zero. The test image validates the ADC channel mapping and loads the compiled program into RTC memory without starting its timer. Threshold calibration and RTC wake execution belong to the supervised trial. [Makeblock light reading](https://github.com/Makeblock-official/CyberPi-Library-for-Arduino/blob/8572c2721f5c34dc7e97d9a59f6f971cd27f0394/lib/cyberpi/src/cyberpi.cpp#L1597-L1601) · [ULP instruction reference](https://docs.espressif.com/projects/esp-idf/en/release-v5.5/esp32/api-reference/system/ulp_instruction_set.html)

## Reproduce the offline trial

Build this directory as an ESP-IDF project for ESP32 using 5.5.6 or 5.5.4. Then run the witness from the OpenMBot checkout.

```sh
python -m scripts.qemu_board_probe --qemu /path/to/qemu-system-xtensa \
    --build /path/to/board-services/build --psram-mib 4
python -m scripts.qemu_board_probe --qemu /path/to/qemu-system-xtensa \
    --build /path/to/board-services/build --psram-mib 8
```

Both toolchains passed in QEMU 9.2.2. The 16 × 16 corner update emitted three commands and 520 data bytes, including eight window bytes. The host C fixture additionally checks odd pixel counts, exact wire bytes, bounds and transfer errors. The QEMU app exercised the single-bank Himem API and restored the allocator's free count to 32 KiB. QEMU exposed 4 MiB even when started with `-m 8M` and has no PSRAM bank-switch MMU model. Both toolchains produced a 160-byte ULP binary that loaded disarmed. The standalone witness prints the results over UART. It leaves the board services inactive. [Espressif QEMU memory model](https://github.com/espressif/esp-toolchain-docs/blob/main/qemu/esp32/README.md)

A separate run of the same 5.5.6 witness exercised two Himem banks in ESP Emulator v1.5.0. With `--chip esp32 --psram-size 8M`, the guest reported 8 MiB and read back distinct patterns through the shared 32 KiB window. The free count returned to 4,227,072 bytes. With `--psram-size 4M`, the guest exercised one bank and restored 32 KiB. Both runs reported zero failures. Physical bank-switch verification remains a bench check. QEMU remains the OpenMBot Link and UART2 emulator. [ESP Emulator CLI](https://github.com/espressif/esp-emulator/blob/v1.5.0/docs/guides/CLI.md)

## Native peripherals and RTC timer in ESP Emulator

Build the standalone project with `-D OPENMBOT_SIM_BOARD_IO=ON` and use the Linux ESP Emulator v1.5.0 executable and the `tools` directory from the matching source tag. The witness attaches the virtual peripherals over loopback before it sends a start byte to the guest. The standard QEMU build keeps this option off. [Co-simulation interface](https://github.com/espressif/esp-emulator/blob/v1.5.0/docs/guides/HOST-INTERFACES.md#co-simulation-over-tcp)

```sh
idf.py -B build-board-io -D OPENMBOT_SIM_BOARD_IO=ON build
python -m scripts.espemu_board_io_probe --emulator /path/to/esp-emu \
    --cosim-tools /path/to/esp-emulator/tools --build /path/to/board-services/build-board-io
```

Both ESP-IDF 5.5.6 and 5.5.4 ran the actual SPI2 DMA writer with the virtual AW9523B on I²C1, SCL GPIO18 and SDA GPIO19. The test received the exact 33 × 33 RGB565 window and all pixel bytes in 2,048-, 128-, and 2-byte transfers. The output register changed only its D/C bit. An incorrect expander ID stopped the LCD transfer before any SPI bytes were sent. [Makeblock I²C pin definitions](https://github.com/Makeblock-official/CyberPi-Library-for-Arduino/blob/8572c2721f5c34dc7e97d9a59f6f971cd27f0394/lib/cyberpi/src/i2c/i2c.h#L6-L7)

On both toolchains the native I²S1 driver captured 256 frames of synthetic 160 kHz, 16-bit stereo PCM using the microphone pin map. One slot carries a full-scale impulse every 16 samples. The other carries a sustained quarter-scale square wave. The witness verifies the exact samples, then emits only peak magnitude, a 64-bit sum of squared PCM counts, and the number of full-scale samples per slot.

| Synthetic input | Peak magnitude | Sum of squares | Full-scale samples |
| --- | ---: | ---: | ---: |
| Impulse | 32,768 | 17,179,869,184 | 16 |
| Sustained | 8,192 | 17,179,869,184 | 0 |

Both inputs have the same RMS amplitude of 8,192 PCM counts. Their peaks distinguish the two fixtures. The PCM buffer stays in guest RAM, and this standalone probe supplies only diagnostic aggregates. The physical mono codec path, labelled impact and motor diagnostic performance, and speaker DAC remain bench checks.

A separate run woke from light sleep and deep sleep using a 50 ms RTC timer. Deep sleep rebooted the guest, preserved the RTC marker and left the loaded ULP program disarmed. [ESP Emulator peripheral support](https://github.com/espressif/esp-emulator/blob/v1.5.0/docs/guides/FEATURES.md#chips)

## Native Link wake trial

Build the [Core image](../../core/README.md#build-and-run) with `OPENMBOT_SIM_MOTION=1` and `OPENMBOT_SIM_STANDBY=1`. The latter adds a standby trigger for the disposable emulator image. The Link task revokes and blocks the emulated authority, acknowledges the request, and enters light sleep with a 300 ms timer bound. After wake it records the hardware-reported reason, checks disarm before handling another command, discards buffered input and the old session, and sends the startup delimiters. The reported sleep time is the monotonic interval around the sleep call and includes entry and exit overhead.

```sh
python -m scripts.espemu_link_standby --emulator /path/to/esp-emu \
    --flash /path/to/standby/flash.bin
```

The witness checks a timer-only light-sleep wake and a UART0 preamble attempt with a timer fallback. It sends a retired-session PING and ARM on both sides of the new `HELLO` and requires no decoded reply in either observation window. The host recovery time includes the two 80 ms observation windows and the fresh Link exchange. The guest measures the sleep call separately on its monotonic clock. The RTC timer deep-sleep case verifies retained RTC memory and reads the startup disarm state captured before the native Link task can dispatch any command. Use `--require-uart` when testing a target expected to wake from UART0 itself. The test only passes that gate when the hardware wake reason reports UART.

The Core builds for ESP-IDF 5.5.6 and 5.5.4 and the 5.5.6 Connected build with radio idle passed both RTC wake stages. Each reported about 298.5 ms in the light-sleep call and answered 128 tagged pings after each light-sleep wake. Rebuilt 5.5.6 Core and 5.5.6/5.5.4 Connected images also passed the startup disarm and retired ARM checks. The strict UART trial returned the timer wake cause on ESP Emulator v1.5.0. Its classic ESP32 model provides RTC timer wake and leaves UART wake unmodeled. [ESP Emulator sleep support](https://github.com/espressif/esp-emulator/blob/v1.5.0/docs/guides/FEATURES.md#chips)

### Awake profiling across standby

With FreeRTOS runtime statistics enabled and tickless idle disabled, add `--require-sleep-profile` to the standby witness. It checks that the native Link standby call was counted, then takes MicroPython health samples before and after a separate `machine.lightsleep()` call in disarmed maintenance. The mixed window reports elapsed time and explicit standby call time. Only the awake windows can report busy percentages. Deep timer wake starts a new profile after reboot. The measured call time includes entry and exit overhead. [Core health counters](../../core/README.md)

### Connected Wi-Fi and TLS recovery

Run the same standby build with the [Connected profile](../../../docs/CONNECTED-TELEMETRY.md#esp32-trial) and an emulator-local access point and TLS receiver. The guest sends telemetry, closes the TLS stream and disables its Wi-Fi station before the timer standby request. After wake it associates again and opens a new authenticated stream with a fresh telemetry epoch. The receiver checks the two sets of native snapshots and their timestamps against the recorded radio shutdown and wake. [ESP-IDF sleep modes](https://docs.espressif.com/projects/esp-idf/en/release-v5.5/esp32/api-reference/system/sleep_modes.html)

```sh
python -m scripts.espemu_link_standby --connected --emulator /path/to/esp-emu \
    --flash /path/to/connected/standby/flash.bin
```

ESP Emulator v1.5.0 passed three runs with ESP-IDF 5.5.6 and two with 5.5.4. Every run received 12 TLS 1.2 states at 20 Hz on each side of a roughly 299 ms light-sleep call. After the RTC wake, Link rejected the retired token, confirmed disarm before `HELLO`, and returned 128 tagged replies. Physical standby, two-device ESP-NOW recovery and board power remain bench checks.

## Supervised wake checks

The existing managed-motion QEMU witness also sends the proposed UART wake preamble, sixteen `0x55` bytes followed by two frame delimiters, with the guest awake. A fresh Link `HELLO` revokes the existing emulated lease, and movement remains refused until explicitly armed. ESP32 UART light sleep can consume the wake-triggering bytes. Physical USB wake and frame recovery, RTC-held wake state, Connected standby, and whole-robot power measurement remain supervised checks. [ESP-IDF sleep modes](https://docs.espressif.com/projects/esp-idf/en/release-v5.5/esp32/api-reference/system/sleep_modes.html)

The supervised sequence starts with UART light sleep, then RTC/ULP deep sleep, then Connected standby. Record the wake cause, a fresh Link session and the disarmed state for each. ESP32 revisions 0 and 1 require automatic RTC peripheral power for ULP wake. The bench also needs calibrated light thresholds and whole-robot power readings before enabling standby by default. [ESP-IDF wake sources](https://docs.espressif.com/projects/esp-idf/en/release-v5.5/esp32/api-reference/system/sleep_modes.html#wakeup-sources)
