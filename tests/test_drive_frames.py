"""Arm + drive for 1 s through the shield motor policy: speed frames with the right bytes go out at >= 10 Hz."""
import shutil
import subprocess
from pathlib import Path

import pytest

CORE = Path(__file__).resolve().parents[1] / "firmware" / "core"

DRIVER = r"""
#include <stdio.h>
#include "mbuild_frames.h"
#include "shield_motor.h"
int main(void) {
    shield_motor_t m; shield_motor_init(&m);
    uint8_t f[MBUILD_FRAME_MAX];
    int sent = 0;
    // 1 ms acquisition passes; constant 12 rpm setpoint for the first 600 ms, then a changed one.
    for (int64_t t = 1000; t < 1001000; t += 1000) {
        float l = t < 600000 ? 12.0f : 15.0f, r = l;
        if (shield_motor_decide(&m, true, l, r, false, t) == SHIELD_MOTOR_SEND_SPEED) {
            size_t n = mbuild_frame_car_speed(f, l, r, SHIELD_MOTOR_EXPIRY_MS);
            printf("%d", sent++);
            for (size_t i = 0; i < n; ++i) printf(" %02x", f[i]);
            printf("\n");
        }
    }
    return 0;
}
"""


@pytest.mark.skipif(shutil.which("cc") is None, reason="no host C compiler")
def test_drive_second_sends_nonzero_speed_frames_at_10hz_or_more(tmp_path):
    source = tmp_path / "d.c"
    source.write_text(DRIVER)
    binary = tmp_path / "d"
    d = CORE / "drivers"
    subprocess.run(["cc", "-std=c11", "-Wall", "-Werror", f"-I{d}", str(source), str(d / "mbuild_frames.c"),
                    str(d / "shield_motor.c"), "-lm", "-o", str(binary)], check=True)
    lines = subprocess.run([str(binary)], check=True, capture_output=True, text=True).stdout.splitlines()
    frames = [bytes.fromhex(" ".join(l.split()[1:])) for l in lines]
    assert len(frames) >= 10
    for frame in frames:
        assert frame[:5] == bytes([0xF0, 0x01, 0x67, 0x07, 0x05]) and frame[-1] == 0xF7
    # 12 rpm = float bytes of 0x41400000 in 7-bit groups; the setpoint is nonzero in every frame.
    assert frames[0] != frames[-1]
    assert all(frame[5:12] != bytes(7) for frame in frames)
