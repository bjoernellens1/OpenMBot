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
    const uint8_t off[8] = {0};
    const uint8_t mixed[8] = {255, 0, 128, 1, 100, 200, 50, 10};
    const uint8_t full[8] = {255, 255, 255, 255, 255, 255, 255, 255};
    dump(f, mbuild_frame_sonar_eyes(f, 1, off));
    dump(f, mbuild_frame_sonar_eyes(f, 1, mixed));
    dump(f, mbuild_frame_sonar_eyes(f, 2, full));
    dump(f, mbuild_frame_color_light(f, 2, MBUILD_TYPE_QUAD_COLOR, 0, false));
    dump(f, mbuild_frame_color_light(f, 3, MBUILD_TYPE_QUAD_COLOR, 8, false));
    dump(f, mbuild_frame_color_light(f, 2, MBUILD_TYPE_DUAL_RGB, 4, false));
    dump(f, mbuild_frame_color_light(f, 2, MBUILD_TYPE_QUAD_COLOR, 6, true));
    return 0;
}
"""

# Golden bytes come from the owner's private registry and encoder (command ids, argument types):
# makeblock/mbuild/registry.py:76-90 (0x630F set_led_bri = 2, eight 'byte'),
# :91-113 (0x6311 set_light_color = 16, set_rgb_color = 17, one 'BYTE'), :341-363 (0x6320, same),
# makeblock/mbuild/codec.py:34-41 and frame.py:23-45 (7-bit expansion, sum & 0x7f checksum).
# Reproduced with that encoder; the 0x630F get_centimeter frame (f0 01 63 0f 01 74 f7) matches
# the request in mbuild.c, which confirms the envelope.
EXPECTED = [
    "f0 01 63 0f 02 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 75 f7",
    "f0 01 63 0f 02 7f 01 00 00 00 01 01 00 64 00 48 01 32 00 0a 00 60 f7",
    "f0 02 63 0f 02 7f 01 7f 01 7f 01 7f 01 7f 01 7f 01 7f 01 7f 01 76 f7",
    "f0 02 63 20 10 00 15 f7",
    "f0 03 63 20 10 08 1e f7",
    "f0 02 63 11 10 04 0a f7",
    "f0 02 63 20 11 06 1c f7",
]


@pytest.mark.skipif(shutil.which("cc") is None, reason="no host C compiler")
def test_light_frames_match_reference(tmp_path):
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
