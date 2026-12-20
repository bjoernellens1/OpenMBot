/* SPDX-License-Identifier: MIT */
/* Pure C99 header-only accelerometer full-scale range helpers for the CyberPi
 * MPU-6050/MPU-6886-compatible IMU (REG_ACCEL_CONFIG = 0x1C, AFS_SEL bits [4:3]).
 *
 * Default full-scale range is +/-8 g (OPENMBOT_IMU_ACCEL_FS_G = 8) to avoid
 * collision clipping observed at +/-2 g while preserving clone-safe scale
 * derivation from actual REG_ACCEL_CONFIG read-back.
 */
#ifndef OPENMBOT_IMU_RANGE_H
#define OPENMBOT_IMU_RANGE_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#ifndef OPENMBOT_IMU_ACCEL_FS_G
#define OPENMBOT_IMU_ACCEL_FS_G 8
#endif

static inline bool imu_accel_fs_valid(int fs_g) {
    return fs_g == 2 || fs_g == 4 || fs_g == 8 || fs_g == 16;
}

/* Maps requested full-scale g (2, 4, 8, 16) to REG_ACCEL_CONFIG AFS_SEL value.
 * Fail-closed default for any invalid value is +/-8 g (0x10).
 */
static inline uint8_t imu_accel_fs_to_reg(int fs_g) {
    switch (fs_g) {
        case 2:
            return 0x00u;
        case 4:
            return 0x08u;
        case 8:
            return 0x10u;
        case 16:
            return 0x18u;
        default:
            return 0x10u;
    }
}

/* Decodes AFS_SEL bits [4:3] read back from REG_ACCEL_CONFIG to full-scale g. */
static inline int imu_accel_reg_to_fs_g(uint8_t accel_cfg) {
    return 2 << ((accel_cfg >> 3) & 3u);
}

/* Decodes AFS_SEL bits [4:3] read back from REG_ACCEL_CONFIG to LSB/g. */
static inline float imu_accel_reg_to_lsb(uint8_t accel_cfg) {
    return 16384.0f / (float)(1u << ((accel_cfg >> 3) & 3u));
}

/* Dynamic ~37 mg burst-vs-bytewise register match tolerance in raw accel counts
 * (~606 at +/-2 g matching historical 600, ~303 at +/-4 g, ~152 at +/-8 g,
 * ~76 at +/-16 g), clamped >= 40 counts.
 */
static inline int imu_accel_regs_match_tol_counts(float accel_lsb) {
    if (!(accel_lsb > 0.0f)) {
        return 40;
    }
    if (accel_lsb > 65536.0f) {
        accel_lsb = 65536.0f;
    }
    const int tol = (int)(0.037f * accel_lsb + 0.5f);
    return tol < 40 ? 40 : tol;
}

#ifdef __cplusplus
}
#endif

#endif /* OPENMBOT_IMU_RANGE_H */
