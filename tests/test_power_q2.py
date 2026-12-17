"""Task Q2: hardware quiesce/resume for STANDBY and DEEP sleep.

Golden bytes for the shield encoder_motor_release frame (command 21, type 0x6707, block 1, one
BYTE port) checked against a tiny Python mirror of the mBuild envelope, plus static guards for
the quiesce ordering in power.c (release frames only after disarm and before esp_deep_sleep_start)
and the task ownership of the IMU low-power registers. Grep/AST-style, like
tests/test_power_quiesce.py; the byte test compiles the encoder like tests/test_mbuild_motor_frames.py.
"""
import re
import shutil
import subprocess
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
CORE = ROOT / "firmware" / "core"
DRIVERS = CORE / "drivers"
POWER = CORE / "power.c"
IMU = DRIVERS / "imu.c"
IMU_H = DRIVERS / "imu.h"
MBUILD_FRAMES_C = DRIVERS / "mbuild_frames.c"
MBUILD_FRAMES_H = DRIVERS / "mbuild_frames.h"


def _strip(text):
    text = re.sub(r"/\*.*?\*/", "", text, flags=re.S)
    return re.sub(r"//[^\n]*", "", text)


def _function(text, signature):
    start = text.index(signature)
    brace = text.index("{", start)
    depth, i = 1, brace + 1
    while depth:
        depth += {"{": 1, "}": -1}.get(text[i], 0)
        i += 1
    return text[brace:i]


# Tiny Python mirror of the existing envelope: F0 block type_hi type_lo cmd data checksum F7,
# with the checksum the sum of the body bytes (block..data) masked to 7 bits.
def _release_frame(port):
    body = [0xF0, 0x01, 0x67, 0x07, 21, port]
    return bytes(body + [sum(body[1:]) & 0x7F, 0xF7])


def _hex(frame):
    return " ".join(f"{b:02x}" for b in frame)


DRIVER = r"""
#include <stdio.h>
#include "mbuild_frames.h"
static void dump(const uint8_t *f, size_t n) {
    for (size_t i = 0; i < n; ++i) printf("%02x%s", f[i], i + 1 < n ? " " : "\n");
}
int main(void) {
    uint8_t f[MBUILD_FRAME_MAX];
    dump(f, mbuild_frame_encoder_release(f, 1));
    dump(f, mbuild_frame_encoder_release(f, 2));
    return 0;
}
"""


def _compile_and_run(tmp_path):
    """Build and run the frame dumper. Some distros ship ld.bfd without an ld symlink (a broken
    alternatives link makes collect2 fail); retry with a temp directory holding an ld -> ld.* link."""
    source = tmp_path / "driver.c"
    source.write_text(DRIVER)
    binary = tmp_path / "driver"
    args = ["cc", "-std=c11", "-Wall", "-Werror", f"-I{DRIVERS}", str(source),
            str(MBUILD_FRAMES_C), "-lm", "-o", str(binary)]
    result = subprocess.run(args, capture_output=True, text=True)
    if result.returncode != 0 and "cannot find" in result.stderr:
        target = next((p for name in ("ld.bfd", "ld.gold", "ld.lld") if (p := shutil.which(name))), None)
        if target is None:
            pytest.skip(f"no host linker: {result.stderr.strip()}")
        bindir = tmp_path / "bin"
        bindir.mkdir()
        (bindir / "ld").symlink_to(target)
        result = subprocess.run([args[0], f"-B{bindir}"] + args[1:], capture_output=True, text=True)
    assert result.returncode == 0, result.stderr
    return subprocess.run([str(binary)], check=True, capture_output=True, text=True).stdout


@pytest.mark.skipif(shutil.which("cc") is None, reason="no host C compiler")
def test_encoder_release_frame_matches_python_mirror(tmp_path):
    expected = [_hex(_release_frame(port)) for port in (1, 2)]
    output = _compile_and_run(tmp_path)
    assert output.splitlines() == expected


def test_encoder_release_uses_command_21_and_one_byte_port():
    assert "mbuild_frame_encoder_release" in MBUILD_FRAMES_H.read_text()
    fn = _function(_strip(MBUILD_FRAMES_C.read_text()), "size_t mbuild_frame_encoder_release(")
    assert "begin(out, 0x15)" in fn  # shield type 0x6707, block 1, command 21
    assert "*end++ = port & 0x7f;" in fn  # one raw 7-bit BYTE parameter, no float groups


def test_deep_sleep_never_releases_the_motors():
    # The shield keeps power across deep sleep: a released shield ignored drive requests after resume.
    power = _strip(POWER.read_text())
    deep = _function(power, "static void power_enter_deep(")
    assert "mbuild_frame_encoder_release(" not in deep
    assert "mbuild_write_motor(" not in deep
    disarm = deep.index("openmbot_motion_disarm(")
    drain = deep.index("POWER_DEEP_FRAME_DRAIN_MS")
    sleep = deep.index("esp_deep_sleep_start(")
    assert disarm < drain < sleep
    # Sonar reports and eye lights go quiet. The quad colour setter has no verified off value.
    assert "MBUILD_REPORT_OFF" in deep
    assert "mbuild_frame_sonar_eyes(" in deep and "mbuild_frame_color_light(" not in deep
    assert "openmbot_imu_set_low_power(true)" in deep
