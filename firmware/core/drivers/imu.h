/* SPDX-License-Identifier: MIT */
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "esp_err.h"
#include "imu_rate.h"

// CyberPi onboard IMU (I2C 0x69, MPU-6050-compatible register map) on the board_io bus.
// The chip does the preprocessing: DLPF matched to ODR (imu_rate.h), configurable sample-rate
// divider (200/250/333/500/1000 Hz, default 500 Hz in validated burst mode and auto-capped to
// 200 Hz in byte-wise mode so the 400 kHz I2C bus never saturates), +/-500 dps gyro range,
// OPENMBOT_IMU_ACCEL_FS_G accel range (default +/-8 g, verified by read-back in accel_cfg and
// accel_lsb_per_g), and an on-chip FIFO of accel+gyro samples drained every 8..20 ms. If the
// FIFO does not deliver, configure() retries after a DEVICE_RESET and the task then falls back
// to direct 0x43 gyro reads at 100 Hz (mode IMU_MODE_DIRECT) while retrying the FIFO in the
// background (imu_fifo_policy.h).
enum { IMU_MODE_NONE = 0, IMU_MODE_FIFO = 1, IMU_MODE_DIRECT = 2 };

typedef struct {
    bool ok;                // configured and delivering
    bool burst;             // FIFO reads use validated bursts; false = byte-wise reads
    uint8_t burst_packets;  // packets per burst transaction in use (0 byte-wise, 1, 2 or 4)
    uint8_t read_mode_req;  // 0 auto, 1 byte-wise forced, 2 burst forced (native_core.imu_read_mode)
    uint8_t burst_verdict;  // imu_burst_check.h: 0 pending, 1 pass, 2 fail (byte-wise)
    uint8_t burst_reason;   // imu_burst_reason_t of the last failure (0 none)
    uint16_t burst_pairs;   // self-check pairs read at the last configuration
    int16_t burst_max_accel_step, burst_max_gyro_step, burst_max_temp_step;  // continuity steps seen by the check
    uint32_t read_us, read_us_max;  // FIFO read cost per 14-byte packet, esp_timer microseconds (average, worst)
    uint32_t burst_guard_trips;     // times bursts were turned off again in use
    bool gyro_valid;        // gyro delivers plausible data (imu_gyro_check.h); false while off/stuck/saturated
    uint32_t gyro_bad;      // cumulative samples taken while the gyro was not valid (window rejection)
    uint8_t mode;
    uint8_t who_am_i;
    uint8_t gyro_cfg, accel_cfg;  // read back after configuration
    uint32_t count;         // samples since boot
    // Cumulative raw sums (counts) so a consumer can average over any interval from two snapshots.
    int64_t sum_ax, sum_ay, sum_az, sum_gx, sum_gy, sum_gz;
    int16_t ax, ay, az, gx, gy, gz;  // latest sample (chip axes, raw counts)
    float rate_hz;          // measured sample rate (1 s window)
    float gyro_lsb_per_dps, accel_lsb_per_g;
    int64_t last_us;        // host receipt time of the newest sample (when the task finished reading)
    int64_t sample_us;      // acquisition time of the newest sample, esp_timer us (docs/TIMING.md)
    int32_t period_ns;      // tracked sample period (chip clock drift corrected); sample k back: sample_us - k * period_ns / 1000
    uint32_t stamp_jitter_us;  // slow mean |phase correction| per batch: stamp noise estimate
    uint32_t clock_clamps;  // phase corrections applied by the tracker (diagnostic)
    uint32_t wom_count;     // debounced wake-on-motion events since boot (imu_wom.h, provisional semantics)
    int64_t wom_last_us;    // esp_timer time of the last counted event (0 = none)
    uint8_t wom_axes;       // axes of the last counted event: bit0 X, bit1 Y, bit2 Z
    uint16_t wom_mg;        // active threshold, mg (4 mg register LSB)
    uint32_t fifo_count_max;  // FIFO_COUNT high-water, bytes (1024 = full)
    uint32_t fifo_attempts, fifo_retries;  // FIFO bring-up attempts since boot, background retries from polling mode
    uint16_t fifo_stage_count;  // FIFO_COUNT seen by the last bring-up (diagnostic)
    uint8_t fifo_stage;     // imu_fifo_stage_t of the last bring-up: 0 FIFO active, else where it failed
    uint32_t fifo_overflows, fifo_misaligned, i2c_errors, reinits;
    uint16_t target_hz;     // requested ODR (200/250/333/500/1000 Hz)
    uint16_t active_hz;     // burst-capped active ODR applied to SMPLRT_DIV
    uint8_t dlpf;           // active CONFIG[2:0] DLPF mode (1..3)
    uint8_t poll_ms;        // active FIFO drain period (ms)
    uint32_t ring_seq;      // latest high-rate sample ring sequence
} openmbot_imu_t;

void openmbot_imu_start(void);
// Bring-up probe: pause the IMU task (true) and access registers; resume with false.
// Read-mode override (0 auto, 1 byte-wise, 2 burst unvalidated, -1 read only); returns the requested mode.
int openmbot_imu_read_mode(int mode);
// Requested target ODR in Hz (200/250/333/500/1000; <=0 reads current request). Takes effect after reconfigure.
int openmbot_imu_set_rate_hz(int hz);
// Drain unread high-rate samples oldest-first from the 64-sample ring; returns samples copied (zero allocation).
size_t openmbot_imu_drain(uint32_t *cursor, openmbot_imu_sample_t *out, size_t max_samples);
bool openmbot_imu_hold(bool on);
esp_err_t openmbot_imu_reg_read(uint8_t reg, uint8_t *out, size_t length);
esp_err_t openmbot_imu_reg_write(uint8_t reg, uint8_t value);
// Wake-on-motion threshold in mg: mg > 0 sets it (applied by the IMU task), 0 only reads. Returns the
// requested value after rounding to the 4 mg register LSB.
uint16_t openmbot_imu_wom_threshold(int mg);
// Short critical section copying the struct; no allocation, safe from any task.
openmbot_imu_t openmbot_imu_read(void);
// Low-power request (power manager, before deep sleep): only sets a flag; the IMU task applies it
// between cycles. Low power: gyro off (PWR_MGMT_2 0x6C = 0x07), FIFO disabled, accel kept with
// wake-on-motion armed (ACCEL_INTEL_CTRL 0x69 = 0xC0, WOM INT_ENABLE bits), and the task polls
// only INT_STATUS every 200 ms. Clearing the request re-runs configure() (full 200 Hz FIFO).
void openmbot_imu_set_low_power(bool on);
// Hardware reset sequence: DEVICE_RESET (PWR_MGMT_1 = 0x80), wait, reconfigure (PWR_MGMT_2 cleared, 200 Hz
// FIFO). Blocks up to ~3 s; true when the chip delivers samples again. Not for the IMU task or an ISR.
bool openmbot_imu_device_reset(void);
// True while the chip is in the gyro-standby low-power mode (peripheral power API).
bool openmbot_imu_low_power_active(void);
