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


def test_release_frames_sent_only_after_disarm_and_before_deep_sleep():
    power = _strip(POWER.read_text())
    deep = _function(power, "static void power_enter_deep(")
    disarm = deep.index("openmbot_motion_disarm(")
    release = deep.index("mbuild_frame_encoder_release(")
    sleep = deep.index("esp_deep_sleep_start(")
    assert disarm < release < sleep
    # Both motor ports are released through the motor write path (type 0x6707 shield command).
    assert "mbuild_frame_encoder_release(frame, 1)" in deep
    assert "mbuild_frame_encoder_release(frame, 2)" in deep
    assert deep.count("mbuild_write_motor(") == 2
    # The quiesce frames go out before the chip sleeps: a drain wait sits between them and the sleep.
    drain = deep.index("POWER_DEEP_FRAME_DRAIN_MS")
    assert release < drain < sleep
    # Sensors go quiet too: ultrasonic report off + eyes off, colour light off, IMU low power on.
    assert "MBUILD_REPORT_OFF" in deep
    assert "mbuild_frame_sonar_eyes(" in deep and "mbuild_frame_color_light(" in deep
    assert "openmbot_imu_set_low_power(true)" in deep


def test_imu_low_power_registers_written_only_inside_imu_task():
    imu_source = IMU.read_text()
    imu = _function(_strip(imu_source), "static void imu_task(")
    api = _function(_strip(imu_source), "void openmbot_imu_set_low_power(")
    assert "void openmbot_imu_set_low_power(bool on);" in IMU_H.read_text()
    # The API only sets the request flag; it never touches the bus.
    assert "low_power_req = on" in api and "low_power_dirty = true" in api
    assert "write_reg(" not in api and "read_raw(" not in api and "read_regs(" not in api
    # The gyro-off register (PWR_MGMT_2 0x6C) is written only inside the IMU task, between cycles.
    stripped = _strip(imu_source)
    assert stripped.count("write_reg(REG_PWR_MGMT_2") == 1
    assert stripped.count("write_reg(REG_PWR_MGMT_2") == imu.count("write_reg(REG_PWR_MGMT_2")
    # Low power = gyro off, FIFO disabled, accel kept with wake-on-motion armed (as configure()).
    assert "PWR_MGMT_2_LOW_POWER" in imu
    assert "write_reg(REG_FIFO_EN, 0x00)" in imu
    assert "IMU_WOM_INTEL_ON" in imu and "IMU_WOM_INT_ENABLE" in imu
    # The write is confirmed by a PWR_MGMT_2 read-back; failures count in a static counter.
    assert "read_raw(REG_PWR_MGMT_2" in imu and "low_power_failures" in imu
    # Leaving low power re-runs configure() (full 200 Hz FIFO); the low-power cycle polls only
    # INT_STATUS every 200 ms (the task's existing WOM read, at the slower period).
    assert "configure()" in imu and "LOW_POWER_POLL_MS" in imu
    assert "LOW_POWER_POLL_MS 200" in imu_source


def test_standby_quiesce_and_resume_restores_push_mode():
    power = _strip(POWER.read_text())
    standby = _function(power, "static void power_quiesce_standby(")
    resume = _function(power, "static void power_resume_from_standby(")
    # STANDBY: ultrasonic push slowed to a 200 ms report period, colour report off; IMU untouched.
    assert "ultrasonic_configure(&g_ultrasonic, MBUILD_REPORT_PERIODIC, POWER_STANDBY_SONAR_PERIOD_MS)" in standby
    assert "quad_color_configure(&g_quad_color, MBUILD_REPORT_OFF, 0)" in standby
    assert "openmbot_imu" not in standby  # the IMU stays full in STANDBY (estimation needs it)
    # Resume from STANDBY: boot report settings restored (ultrasonic mode 2 at 30 ms).
    assert "ultrasonic_configure(&g_ultrasonic, MBUILD_REPORT_PERIODIC, ULTRASONIC_DEFAULT_PERIOD_MS)" in resume
    assert "quad_color_configure(&g_quad_color, MBUILD_REPORT_PERIODIC, QUAD_COLOR_DEFAULT_PERIOD_MS)" in resume
    assert "POWER_STANDBY_SONAR_PERIOD_MS 200" in POWER.read_text()
    assert "ULTRASONIC_DEFAULT_PERIOD_MS = 30" in (DRIVERS / "ultrasonic.h").read_text()
    # Both helpers are wired into the level transition in the power task.
    task = _function(power, "static void power_task(")
    assert "power_quiesce_standby()" in task and "power_resume_from_standby()" in task