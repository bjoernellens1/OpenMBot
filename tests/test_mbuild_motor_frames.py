import shutil
import subprocess
from pathlib import Path

import pytest

CORE = Path(__file__).resolve().parents[1] / "firmware" / "core"

DRIVER = r"""
#include <stdio.h>
#include "mbuild_frames.h"
static void dump(const uint8_t *f, size_t n) {
    for (size_t i = 0; i < n; ++i) printf("%02x%s", f[i], i + 1 < n ? " " : "\n");
}
int main(void) {
    uint8_t f[MBUILD_FRAME_MAX];
    dump(f, mbuild_frame_car_speed(f, 30.0f, -30.0f, 0));
    dump(f, mbuild_frame_car_speed(f, 30.0f, -30.0f, 250));
    dump(f, mbuild_frame_car_stop(f));
    dump(f, mbuild_frame_encoder_speed(f, 1, 30.0f));
    return 0;
}
"""

EXPECTED = [
    "f0 01 67 07 05 00 00 40 0f 04 00 00 40 0f 0c 00 00 00 00 00 00 00 00 00 22 f7",
    "f0 01 67 07 05 00 00 40 0f 04 00 00 40 0f 0c 7a 01 00 00 00 00 00 00 00 1d f7",
    "f0 01 67 07 09 00 00 78 f7",
    "f0 01 67 07 13 01 00 00 40 0f 04 56 f7",
]


@pytest.mark.skipif(shutil.which("cc") is None, reason="no host C compiler")
def test_motor_frames_match_reference(tmp_path):
    source = tmp_path / "driver.c"
    source.write_text(DRIVER)
    binary = tmp_path / "driver"
    subprocess.run(
        ["cc", "-std=c11", "-Wall", "-Werror", f"-I{CORE / 'drivers'}", str(source),
         str(CORE / "drivers" / "mbuild_frames.c"), "-lm", "-o", str(binary)],
        check=True,
    )
    output = subprocess.run([str(binary)], check=True, capture_output=True, text=True).stdout
    assert output.splitlines() == EXPECTED
