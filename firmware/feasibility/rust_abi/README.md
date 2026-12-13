# Rust ABI on the public CyberPi emulator build

This [issue #7](https://github.com/bjoernellens1/OpenMBot/issues/7) experiment calls a Rust function from MicroPython through the Xtensa C ABI. It runs in a disposable QEMU guest.

## Build the Rust library

Prepare the pinned MicroPython source and partition table from the [public Core recipe](../../../docs/PUBLIC-QEMU-IMAGE.md). Run these commands on a Linux x86-64 host in the same shell, with its `work`, `idf_image` and `openmbot_checkout` variables still set. The compiler download is approximately 177 MB.

```bash
mkdir -p "$work/abi" "$work/rust-tools" "$work/rust-src"
cp -r "$openmbot_checkout/firmware/feasibility/rust_abi/." "$work/abi/"
(
  set -eu
  cd "$work"
  release=https://github.com/esp-rs/rust-build/releases/download/v1.96.0.0
  compiler=rust-1.96.0.0-x86_64-unknown-linux-gnu.tar.xz
  source=rust-src-1.96.0.0.tar.xz
  curl -fLO "$release/$compiler"
  curl -fLO "$release/$source"
  sha256sum --check <<'SUMS'
d9c5cdd1195badb7fe90ff7ce2ef565b407339e73e0783434e667a7bd262bd66  rust-1.96.0.0-x86_64-unknown-linux-gnu.tar.xz
0b2fd851e0abac572a19224a4f1fdf230f88e1746ba821659c9da94b82157f1c  rust-src-1.96.0.0.tar.xz
SUMS
  tar -xJf "$compiler" -C rust-tools --strip-components=1 \
    --exclude='*/rust-docs' --exclude='*/rust-docs-json-preview' \
    --exclude='*/rustfmt-preview' --exclude='*/clippy-preview'
  tar -xJf "$source" -C rust-src --strip-components=1
  host=x86_64-unknown-linux-gnu
  ln -s "$PWD/rust-src/rust-src/lib/rustlib/src" rust-tools/rustc/lib/rustlib/src
  ln -s "$PWD/rust-tools/rust-std-$host/lib/rustlib/$host/lib" \
    "rust-tools/rustc/lib/rustlib/$host/lib"
  CARGO_HOME="$PWD/cargo-home" RUSTC="$PWD/rust-tools/rustc/bin/rustc" \
    CARGO_TARGET_DIR="$PWD/rust-target" ./rust-tools/cargo/bin/cargo build \
    --manifest-path abi/Cargo.toml --release --locked --target xtensa-esp32-none-elf \
    -Z build-std=core
)
```

## Link and boot the guest

The full Cargo archive resolved `memset` to Rust’s `compiler_builtins` in cached flash. Calling it while the cache was disabled during flash initialization produced a repeatable boot panic in QEMU. Extract the single object containing the Rust function and give ESP-IDF a new archive containing only that object. The probe object has no unresolved symbols. ESP-IDF supplies its regular runtime support.

```bash
(
  set -eu
  archive="$work/rust-target/xtensa-esp32-none-elf/release/libopenmbot_rust_probe.a"
  member=$(ar t "$archive" | grep '^openmbot_rust_probe-.*-cgu\.0\.rcgu\.o$')
  ar p "$archive" "$member" > "$work/abi/rust_probe.o"
  undefined=$(nm -u "$work/abi/rust_probe.o")
  test -z "$undefined"
  ar rcs "$work/abi/libopenmbot_rust_probe.a" "$work/abi/rust_probe.o"
  podman run --rm --userns=keep-id --volume "$work:/work:Z" \
    --workdir /work/source/ports/esp32 "$idf_image" sh -ec '
      make -C ../../mpy-cross -j 6
      make BOARD=ESP32_GENERIC BOARD_VARIANT=SPIRAM submodules
      make -j 6 BOARD=ESP32_GENERIC BOARD_VARIANT=SPIRAM \
        USER_C_MODULES=/work/abi/micropython.cmake
    '
)
```

Pack the disposable 8 MiB `flash.bin` with a fresh FAT volume using the public Core recipe. From the OpenMBot checkout, set `qemu` to the absolute path of Espressif's Xtensa QEMU executable and run the test below. It checks ordinary values, rollover and a result with its high bit set.

```bash
python3 - "$qemu" "$work" <<'PY'
from pathlib import Path
import subprocess
import sys

from scripts.qemu_mbuild_smoke import _connect_uart, _read_console, _read_program, _send_program

qemu, work = sys.argv[1], Path(sys.argv[2])
program = """\
import rust_probe
print(tuple(rust_probe.mix(value, seed) for value, seed in (
    (3, 7), (42, 15), (0x12345678, 0), (0xffffffff, 0xffffffff),
    (0x04000000, 0), (0x80000000, 0))))
"""
expected = "(103, 1359, 1183502082, 0, 2147483648, 16)"
command = [
    qemu, "-nographic", "-machine", "esp32", "-m", "4M", "-monitor", "none", "-nic", "none",
    "-serial", "unix:console.sock,server=on,wait=on",
    "-drive", "file=flash.bin,if=mtd,format=raw",
]
with subprocess.Popen(command, cwd=work, stdin=subprocess.DEVNULL,
                      stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL) as process:
    try:
        with _connect_uart(work / "console.sock", process) as console:
            _read_console(console, b">>> ", "cold boot")
            console.sendall(b"\x01")
            _read_console(console, b"CTRL-B to exit\r\n>", "raw REPL entry")
            _send_program(console, program)
            actual = _read_program(console, "Rust ABI probe")
            if actual != expected:
                raise SystemExit(f"expected {expected}, received {actual}")
            print(actual)
    finally:
        process.terminate()
PY
```

On Espressif QEMU 9.2.2, all six vectors returned the expected values. The linked ELF contains the 17-byte `openmbot_rust_mix` function. The application measures 621,968 bytes, up 128 bytes from the 621,840-byte Core baseline. Effective `sdkconfig` and the partition table matched byte-for-byte. The existing read-only SDK witness also passed four sensor states and same-guest reattach over virtual UART0 and UART2 on this build. The experiment measures the call boundary for one inert function.

Three fresh boots of each image produced the same idle MicroPython free heap of 4,180,080 bytes after garbage collection. Free space in one internal ESP-IDF data heap region fell by 24 bytes, from 119,608 to 119,584, with its largest block unchanged at 118,784 bytes. The emulated PSRAM region had the same 4,134,464 free bytes and largest 4,128,768-byte block in both builds.
