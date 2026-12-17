# Building the CyberPi firmware

The firmware is the MicroPython 1.29.0 port for ESP32 plus OpenMBot's native modules, built in
the official Espressif container. Two one-command scripts reproduce the build:

- `scripts/build_firmware.sh` — the standard image (Wi-Fi, Link TCP, MAVLink, OTA).
- `scripts/build_gamepad_image.sh` — the same image with the DualShock 4 gamepad add-on
  (see [GAMEPAD.md](GAMEPAD.md) for the BTstack licence terms).

## Requirements

- **podman** (or **docker** as a fallback): the build runs entirely inside
  `docker.io/espressif/idf:v5.5.6`.
- **git** (for the pinned sources and ESP32 submodules).
- **~10 GB of free disk** (source tree, build tree, managed components cache; the gamepad
  add-on adds another checkout of Bluepad32/BTstack under `<work>/gamepad`).
- **~10 minutes for the first build** on a 4-core machine; later builds are incremental.
- No `sudo` anywhere. The build downloads the pinned source trees, their required submodules
  and the container image.

## Standard image

```sh
scripts/build_firmware.sh                       # work dir: ~/.cache/openmbot-build
scripts/build_firmware.sh --work /tmp/omfb --out out/micropython.bin
```

Options:

| Option | Effect |
|---|---|
| `--work DIR` | work directory (default `~/.cache/openmbot-build`); the clone and build live here |
| `--out FILE` | also copy the finished `micropython.bin` to `FILE` |
| `--usb-only` | build without the Wi-Fi link patch (USB-serial-only image) |
| `--clean` | remove the work directory first |
| `--install HOST` | after the build, run `python scripts/ota_wifi.py <image> --host HOST` |
| `--dry-run` | print the planned steps (clone, patches, container run) without doing anything |

The script is idempotent: it clones MicroPython `v1.29.0`
(`0fd6c573ea815774668bbb16b8e197c8822368b2`, the commit is verified), applies
`firmware/core/micropython-v1.29.0-{qemu-core,native-link,motion-reset,wifi-link}.patch` in that
order, initializes the pinned Berkeley DB, MicroPython library and TinyUSB submodules,
copies `partitions-openmbot.csv` into `ports/esp32/`, appends
`firmware/core/sdkconfig.cyberpi` to `ports/esp32/boards/sdkconfig.spiram_esp32`, builds
`mpy-cross` and then `ports/esp32` (`BOARD=ESP32_GENERIC BOARD_VARIANT=SPIRAM`) inside the
container. If the recorded patch hashes in the work dir match, the tree is reused instead of
re-created. At the end it prints the output image path and its sha256.

## Gamepad add-on image

```sh
scripts/build_gamepad_image.sh                            # prompts for the BTstack licence
scripts/build_gamepad_image.sh --accept-btstack-licence   # non-interactive
```

Same options as above (plus `--accept-btstack-licence` for CI/non-interactive runs). Before
anything else it shows the BTstack (BlueKitchen) licence notice — personal, non-commercial use
only — and refuses to continue unless you type `yes` or pass `--accept-btstack-licence`. It then
fetches Bluepad32 at `d49ff7afb30ea29317d913b1fdea4434515cfe6e` with its BTstack submodule
(`external/btstack` at `9edb5d82ea6ec4466a393415d65030929330acdf`) into `<work>/gamepad`
(never into the repo), and builds with the additional
`micropython-v1.29.0-gamepad.patch` and `OPENMBOT_GAMEPAD=1`,
`OPENMBOT_BLUEPAD32_DIR=/work/bluepad32`,
`OPENMBOT_GAMEPAD_COMPONENTS=/openmbot/firmware/core/gamepad`. The gamepad build uses a
separate work tree (`<work>/gamepad`) so the standard build is unaffected.

## Installing

Over Wi-Fi (robot on the network, default host `10.42.0.230`):

```sh
scripts/build_firmware.sh --install 10.42.0.230
# or, by hand:
python scripts/ota_wifi.py <work>/build/micropython.bin --host 10.42.0.230
```

Over USB (cable connected, port e.g. `/dev/ttyUSB0`):

```sh
python scripts/usb_install.py --device /dev/ttyUSB0 --image <work>/build/micropython.bin
```

The build prints the image path and sha256; record them so you can verify what is on the robot.
