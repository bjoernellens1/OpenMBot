# OpenMBot Sonar Outlier / Floor-Echo / Multipath FP32 filter (MicroPython + CPython compatible, zero NumPy).
# Bit-accurate Python mirror of firmware/core/sonar_filter_fp32.h (S2_small_8h: 10 -> 8 -> 1, 97 params = 388 B .rodata).

from firmware.core.hybrid_map import SonarFilterFP32

SONAR_FP32_IN = 10
SONAR_FP32_HID = 8
SONAR_FP32_PARAMS = 97
SONAR_FP32_BYTES = 388
SONAR_FP32_THRESH = 0.45

__all__ = [
    "SONAR_FP32_IN",
    "SONAR_FP32_HID",
    "SONAR_FP32_PARAMS",
    "SONAR_FP32_BYTES",
    "SONAR_FP32_THRESH",
    "SonarFilterFP32",
]
