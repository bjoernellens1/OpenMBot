/* SPDX-License-Identifier: MIT */
#pragma once

#include <stdint.h>

/* Wake-on-motion helpers (pure integer C, header only; compiled on the host by tests/test_imu_wom.py).
 * Register semantics follow the MPU-6886 datasheet and are PROVISIONAL for this unit (WHO_AM_I 0x2E,
 * unidentified variant): ACCEL_WOM_X/Y/Z_THR 0x20..0x22 with LSB = 4 mg, ACCEL_INTEL_CTRL 0x69
 * (bit7 enable, bit6 compare-to-previous), INT_ENABLE 0x38 and INT_STATUS 0x3A with the WOM bits
 * at 5 (X), 6 (Y), 7 (Z). Measured on the robot: 0x20..0x22 are writable, 0x69 reads 0x00 at reset. */
enum {
    IMU_WOM_THR_X = 0x20, IMU_WOM_THR_Y = 0x21, IMU_WOM_THR_Z = 0x22,
    IMU_WOM_INT_ENABLE = 0x38, IMU_WOM_INT_STATUS = 0x3A, IMU_WOM_INTEL_CTRL = 0x69,
    IMU_WOM_BITS = 0xE0,           // INT_ENABLE / INT_STATUS bits 5..7
    IMU_WOM_INTEL_ON = 0xC0,       // ACCEL_INTEL_EN | ACCEL_INTEL_MODE (compare with previous sample)
    IMU_WOM_LSB_MG = 4,
    IMU_WOM_DEFAULT_MG = 50,
    IMU_WOM_DEBOUNCE_US = 200000,
};

// Threshold in mg -> register value, rounded to nearest LSB and clamped to 1..255 (0 would fire on noise).
static inline uint8_t imu_wom_mg_to_reg(uint32_t mg) {
    uint32_t reg = (mg + IMU_WOM_LSB_MG / 2) / IMU_WOM_LSB_MG;
    return (uint8_t)(reg < 1 ? 1 : reg > 255 ? 255 : reg);
}

static inline uint32_t imu_wom_reg_to_mg(uint8_t reg) {
    return (uint32_t)reg * IMU_WOM_LSB_MG;
}

// INT_STATUS -> axis mask (bit0 X, bit1 Y, bit2 Z).
static inline uint8_t imu_wom_axes(uint8_t int_status) {
    return (uint8_t)((int_status >> 5) & 7);
}

// True when an event at now_us counts (first event, or at least the debounce after the last counted one).
static inline int imu_wom_accept(int64_t now_us, int64_t last_us) {
    return last_us == 0 || now_us - last_us >= IMU_WOM_DEBOUNCE_US;
}
