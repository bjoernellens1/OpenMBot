"""Accelerometer full scale +/-8 g (docs/CONTACT.md "Accelerometer range"): the bring-up writes ACCEL_CONFIG next to GYRO_CONFIG and every
scale in the firmware is derived from the read-back register, not from an assumed +/-2 g."""
import re
from pathlib import Path

CORE = Path(__file__).resolve().parents[1] / "firmware" / "core"


def test_bring_up_writes_the_accel_range_and_the_scale_comes_from_the_readback():
    code = re.sub(r"//[^\n]*", "", (CORE / "drivers/imu.c").read_text())
    assert "#define ACCEL_FS_8G 0x10" in code
    assert code.index("write_reg(REG_GYRO_CONFIG, GYRO_FS_500DPS)") < code.index("write_reg(REG_ACCEL_CONFIG, ACCEL_FS_8G)") < code.index("read_raw(REG_ACCEL_CONFIG, &accel_cfg, 1)")
    assert "accel_lsb = 16384.0f / (float)(1 << ((accel_cfg >> 3) & 3))" in code
    assert (0x10 >> 3) & 3 == 2 and 16384 / (1 << 2) == 4096          # AFS_SEL 2 -> 4096 LSB/g
    assert code.count("write_reg(REG_ACCEL_CONFIG") == 1


def test_no_consumer_hardcodes_the_2g_scale():
    for path in CORE.rglob("*.[ch]"):
        if "third_party" in path.parts or path.name in ("audio.c", "audio_synth.c") or path.name.startswith("mavlink_msg"):
            continue
        for line in path.read_text(errors="ignore").splitlines():
            if re.search(r"\b16384(\.0f?)?\b", line) and "accel" in line.lower() and "accel_lsb = 16384.0f /" not in line:
                raise AssertionError(f"{path.name}: {line.strip()}")
