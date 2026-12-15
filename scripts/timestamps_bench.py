"""Micro-benchmark of the device stamping arithmetic (host-compiled C, docs/TIMING.md).

  python -m scripts.timestamps_bench

Reports nanoseconds per call on this host for the UART back-dating / request-reply midpoint / echo
correction path (once per mBuild frame) and for the IMU FIFO clock tracker (once per FIFO batch,
which covers about four samples). The ESP32-S3 core is roughly 10-30x slower per integer op than a
desktop; the absolute cost stays far below the 1 us cost of esp_timer_get_time() itself.
"""

import ctypes
import os
import pathlib
import subprocess
import sys
import tempfile

ROOT = pathlib.Path(__file__).resolve().parents[1]


def build_library(directory):
    out = pathlib.Path(directory) / ("libtimestamps.dll" if os.name == "nt" else "libtimestamps.so")
    library_flags = ["-static-libgcc"] if os.name == "nt" else ["-fPIC"]
    subprocess.run(
        ["cc", "-O2", "-shared", *library_flags, "-I", str(ROOT / "firmware/core"), "-I", str(ROOT / "firmware/core/drivers"),
         str(ROOT / "tests/timestamps_host.c"), "-o", str(out)], check=True)
    lib = ctypes.CDLL(str(out))
    lib.ts_bench_backdate.restype = lib.ts_bench_imu.restype = ctypes.c_double
    lib.ts_bench_backdate.argtypes = lib.ts_bench_imu.argtypes = [ctypes.c_long]
    return lib


def main():
    with tempfile.TemporaryDirectory() as directory:
        lib = build_library(directory)
        n = 20_000_000
        print("mBuild frame stamp (back-date + midpoint + echo): %.1f ns/frame" % lib.ts_bench_backdate(n))
        print("IMU FIFO batch clock (per batch of ~4 samples):   %.1f ns/batch" % lib.ts_bench_imu(n))
    return 0


if __name__ == "__main__":
    sys.exit(main())
