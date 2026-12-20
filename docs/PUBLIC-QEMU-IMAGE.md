# Build a disposable QEMU image from public source

This recipe builds a USB-only QEMU profile from the ESP32 SPIRAM variant of MicroPython 1.28.0 and adds a preformatted FAT volume. The application is 621,840 bytes and the generated flash image is 8 MiB. The same recipe with the upstream generic profile produces a 1,528,304-byte app. Both passed the read-only UART2 and native SDK smoke tests. [MicroPython ESP32 build guide](https://github.com/micropython/micropython/blob/v1.28.0/ports/esp32/README.md) · [ESP-IDF 5.4.2 container](https://hub.docker.com/layers/espressif/idf/v5.4.2/images/sha256-4666cc8e769710b8f2346ba683b6ec1dd9550e2e4fe12fed5ca6e6591290f372)

From an OpenMBot checkout on a Linux host with Podman, Git, Python 3, `mkfs.fat`, `mcopy` and Espressif's Xtensa QEMU, build in a private temporary directory. The first build fetches public dependencies.

```bash
umask 077
openmbot_checkout=$(pwd)
work=$(mktemp -d "${TMPDIR:-/tmp}/openmbot-public-qemu.XXXXXX")
idf_image=docker.io/espressif/idf@sha256:4666cc8e769710b8f2346ba683b6ec1dd9550e2e4fe12fed5ca6e6591290f372
git clone --depth 1 --branch v1.28.0 https://github.com/micropython/micropython.git "$work/source"
test "$(git -C "$work/source" rev-parse HEAD)" = e0e9fbb17ed6fd06bb76e266ae554784c9c80804
git -C "$work/source" apply \
  "$openmbot_checkout/firmware/usb_link/micropython-v1.28.0-qemu-network-free.patch"
port="$work/source/ports/esp32"
cat > "$port/partitions-openmbot-qemu.csv" <<'CSV'
nvs, data, nvs, 0x9000, 0x4000
otadata, data, ota, 0xd000, 0x2000
phy_init, data, phy, 0xf000, 0x1000
ota_0, app, ota_0, 0x10000, 0x300000
ota_1, app, ota_1, 0x310000, 0x300000
vfs, data, fat, 0x610000, 0x1f0000
CSV
cat >> "$port/boards/sdkconfig.spiram" <<'CONFIG'

CONFIG_ESPTOOLPY_FLASHSIZE_8MB=y
CONFIG_PARTITION_TABLE_CUSTOM_FILENAME="partitions-openmbot-qemu.csv"
CONFIG
podman run --rm --userns=keep-id --volume "$work:/work:Z" \
  --workdir /work/source/ports/esp32 "$idf_image" sh -ec '
    make -C ../../mpy-cross -j 6
    make BOARD=ESP32_GENERIC BOARD_VARIANT=SPIRAM submodules
    make -j 6 BOARD=ESP32_GENERIC BOARD_VARIANT=SPIRAM
  '
```

Run the recipe with the patch step omitted to reproduce the upstream generic baseline. Keep a fresh build directory per profile to regenerate MicroPython's frozen modules. The USB-only profile retains full Newlib and hashing support. The linked binary has no Wi-Fi, lwIP, TLS or Bluetooth component contribution.

Fill unallocated flash and slot B with `0xff`, then place the build artifacts and FAT12 volume at the partition offsets. The 4 KiB FAT sector size matches the MicroPython block device for `vfs`.

```bash
build="$port/build-ESP32_GENERIC-SPIRAM"
truncate -s $((0x1f0000)) "$work/vfs.fat"
mkfs.fat -F 12 -S 4096 "$work/vfs.fat"
python3 - "$build" "$work/vfs.fat" "$work/flash.bin" <<'PY'
from pathlib import Path
import sys

build, fat, output = map(Path, sys.argv[1:])
flash = bytearray(b"\xff" * 0x800000)
regions = (
    (0x1000, 0x8000, build / "bootloader/bootloader.bin"),
    (0x8000, 0x9000, build / "partition_table/partition-table.bin"),
    (0xd000, 0xf000, build / "ota_data_initial.bin"),
    (0x10000, 0x310000, build / "micropython.bin"),
    (0x610000, 0x800000, fat),
)
for start, stop, path in regions:
    data = path.read_bytes()
    if not data or len(data) > stop - start:
        raise SystemExit(f"{path.name} does not fit its flash region")
    flash[start:start + len(data)] = data
with output.open("xb") as file:
    file.write(flash)
PY
```

Pass the image to the read-only witness. It starts the generic ESP32 QEMU machine with 4 MiB PSRAM and stages the Link files on a disposable copy.
If the default temporary filesystem runs out of quota, set `TMPDIR` to a private, writable directory on a filesystem with available space before running the witnesses. On Linux, the witness clients use `/proc/self/fd` to connect when the temporary workspace has a long path.

```bash
python3 -m scripts.qemu_mbuild_smoke --qemu /path/to/qemu-system-xtensa \
  --flash "$work/flash.bin" --link
python3 -m scripts.qemu_mbuild_smoke --qemu /path/to/qemu-system-xtensa \
  --flash "$work/flash.bin" --sdk
```

## Program and recover over virtual serial

The maintenance witness uses Linux pseudoterminals, `socat` and upstream `mpremote`. With your Python environment active, run `python3 -m pip install -r "$work/source/tools/mpremote/requirements.txt"` to install pySerial and platformdirs. The witness invokes the script from the pinned MicroPython checkout. [MicroPython maintenance commands](https://docs.micropython.org/en/v1.28.0/reference/mpremote.html)

```sh
python3 -m scripts.qemu_maintenance_smoke --qemu /path/to/qemu-system-xtensa \
  --flash "$work/flash.bin" --mpremote "$work/source/tools/mpremote/mpremote.py"
```

On November QEMU 9.2.2, the public USB-only image entered maintenance from Link and accepted a Python startup script over virtual serial. The uploaded file matched its readback, and a cold boot ran the program and saved its computed result, `45`, on FAT. A deliberately failing startup script returned to the MicroPython prompt with that file intact. The witness restored the original startup over the same virtual serial path. The next boot passed all twelve Link telemetry exchanges and restored Ctrl-C in maintenance. The test verifies the input image stays byte-for-byte unchanged.

## Emulated update and rollback

Build both profiles above in separate work directories. Use `flash.bin` from the generic build and `micropython.bin` from the USB-only build. The OTA runner requires slot A to be confirmed in its input image. Boot a disposable copy of the generic image once. With the erased OTA metadata and no factory partition in this layout, the ESP-IDF bootloader records slot A as valid on the first successful boot. [ESP-IDF bootloader source](https://github.com/espressif/esp-idf/blob/v5.4.2/components/bootloader_support/src/bootloader_utility.c)

Run these commands from a checkout containing the OTA runner. Use absolute paths for QEMU and both build outputs. The runner also needs `fsck.fat`. [OTA witness](https://github.com/bjoernellens1/OpenMBot/pull/27)

```bash
qemu=/path/to/qemu-system-xtensa
generic_flash=/path/to/generic-work/flash.bin
core_app=/path/to/core-work/source/ports/esp32/build-ESP32_GENERIC-SPIRAM/micropython.bin
ota_work=$(mktemp -d "${TMPDIR:-/tmp}/openmbot-public-ota.XXXXXX")
cp "$generic_flash" "$ota_work/flash.bin"
python3 - "$qemu" "$ota_work" <<'PY'
from pathlib import Path
import sys

from scripts.qemu_console import boot_qemu, connect_uart, read_console

qemu, work = sys.argv[1], Path(sys.argv[2])
with boot_qemu(qemu, work) as process:
    with connect_uart(work / "console.sock", process) as console:
        read_console(console, b">>> ", "first boot of the generic application")
PY
python3 -m scripts.qemu_ota_smoke --qemu "$qemu" \
  --flash "$ota_work/flash.bin" --candidate "$core_app"
```

The witness staged the 621,840-byte USB-only application on shared FAT and installed it from the guest. It rejected a bad digest, recovered after three written blocks, verified the completed write and rolled back the unconfirmed slot B boot. Confirming B kept it selected after a restart. Files written by both applications survived, and FAT consistency passed.

### Update an image that already uses native Link

Confirm slot A by booting a disposable copy of the native Core image and completing `HELLO` and `PING`. Use a second native application binary for slot B. The two flags select Link maintenance for the respective slot. At each boot of a Link slot, the witness establishes a session, verifies a tagged reply and enters maintenance for the flash and filesystem checks.

```bash
python3 -m scripts.qemu_ota_smoke --qemu "$qemu" \
  --flash "$ota_work/flash.bin" --candidate "$core_app" \
  --native-link-base --native-link-candidate
```

QEMU 9.2.2 passed this path from the ESP-IDF 5.5.4 Core in slot A to the ESP-IDF 5.5.6 Core in slot B, both with MicroPython 1.29.0. The guest rejected a bad digest, booted A after a three-block interruption, and matched the completed B write. The unconfirmed B boot rolled back to A. Confirmation kept B active on restart. Both user files survived and the FAT check passed.

### Deliver the candidate over the virtual UART

To exercise serial delivery as well as rollback, start with the confirmed slot A image from the previous example. Copy it to a new QEMU workspace. Use the same candidate and the pinned upstream `mpremote`. The transfer can take several minutes in QEMU.

```bash
(
  set -e
  mpremote=/path/to/core-work/source/tools/mpremote/mpremote.py
  serial_work=$(mktemp -d "${TMPDIR:-/tmp}/openmbot-serial-ota.XXXXXX")
  cp "$ota_work/flash.bin" "$serial_work/flash.bin"

  python3 - "$qemu" "$mpremote" "$core_app" "$serial_work" <<'PY'
from pathlib import Path
import subprocess
import sys

from scripts.qemu_console import boot_qemu, connect_uart, read_console
from scripts.qemu_maintenance_relay import maintenance_port

qemu, mpremote, candidate = sys.argv[1:4]
work = Path(sys.argv[4])
uart = work / "console.sock"
with boot_qemu(qemu, work) as process:
    with connect_uart(uart, process) as console:
        read_console(console, b">>> ", "cold boot of confirmed slot A")
    with maintenance_port(uart, work) as port:
        remote = [mpremote, "connect", str(port), "resume"]
        subprocess.run([*remote, "fs", "cp", candidate, ":/update.bin"], check=True, timeout=900)
        subprocess.run([*remote, "exec", "import os; os.sync()"], check=True, timeout=30)
PY
  python3 -m scripts.qemu_ota_smoke --qemu "$qemu" \
    --flash "$serial_work/flash.bin" --candidate "$core_app" --candidate-on-fat
)
```

The runner compares the uploaded FAT file byte for byte with the host build before writing the inactive slot. The guest verifies the candidate digest before activation, and the runner checks readback, rollback and persisted user files.

## Optional Rust ABI experiment

The [Rust probe](../firmware/feasibility/rust_abi/README.md) uses this public Core build to exercise a minimal Rust-to-MicroPython call in QEMU.
