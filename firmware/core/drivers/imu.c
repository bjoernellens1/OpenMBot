/* SPDX-License-Identifier: MIT */
// CyberPi onboard IMU driver (docs/MAVLINK.md, firmware/core/README.md). Device 0x69 on the
// board_io I2C bus, MPU-6050-compatible register map, WHO_AM_I reads 0x2e on this unit.
// Preprocessing runs on the chip: DLPF ~42 Hz, 200 Hz sample rate, +/-500 dps gyro,
// OPENMBOT_IMU_ACCEL_FS_G accel range (default +/-8 g, verified by read-back), accel+gyro FIFO.
// The tick path (imu_task poll) allocates nothing, never prints and only takes the spinlock
// to copy/publish a struct.

#include <string.h>

#include "driver/i2c_master.h"
#ifdef CONFIG_PM_ENABLE
#include "esp_pm.h"
#endif
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/idf_additions.h"
#include "freertos/task.h"

#include "board_io.h"
#include "imu.h"
#include "imu_burst_check.h"
#include "imu_clock.h"
#include "imu_fifo_policy.h"
#include "imu_gyro_check.h"
#include "imu_range.h"
#include "imu_wom.h"
#include "../stamp.h"
#if OPENMBOT_MAVLINK
#include "../native_mavlink.h"
#endif

#define ADDR_IMU 0x69
#define I2C_HZ 400000
#define I2C_TIMEOUT_MS 10

#define REG_SMPLRT_DIV 0x19
#define REG_CONFIG 0x1A
#define REG_GYRO_CONFIG 0x1B
#define REG_ACCEL_CONFIG 0x1C
#define REG_FIFO_EN 0x23
#define REG_ACCEL_XOUT 0x3B
#define REG_GYRO_XOUT 0x43
#define REG_USER_CTRL 0x6A
#define REG_PWR_MGMT_1 0x6B
#define REG_PWR_MGMT_2 0x6C
#define REG_FIFO_COUNT 0x72
#define REG_FIFO_RW 0x74
#define REG_WHO_AM_I 0x75

#define SMPLRT_DIV_200HZ 4       // 1 kHz gyro rate with DLPF on / (1 + 4) (used for safe boot/bring-up)
#define DLPF_42HZ 3              // CONFIG[2:0] = 3: gyro 42 Hz, accel 44 Hz
#define GYRO_FS_500DPS 0x08
#define NOMINAL_RATE_HZ 200.0f
#define DIRECT_RATE_HZ 100.0f
#define FIFO_SAMPLE_BYTES 14     // accel xyz, temp, gyro xyz (this MPU-6886/6887-family chip always packs temp; measured: 12-byte packets misaligned)
#define FIFO_BURST_SAMPLES 16
#define FIFO_MAX_BURSTS 4
#define FIFO_OVERFLOW_BYTES 1008 // 1024-byte FIFO: reset before the chip overwrites mid-sample
#define POLL_MS 20
#define DIRECT_POLL_MS 10
#define LOW_POWER_POLL_MS 200        // low power: the task polls only INT_STATUS this often
#define PWR_MGMT_2_LOW_POWER 0x07    // gyro off, accel + WOM kept (write then read back to confirm)
#define STACK_BYTES 4096
#define MAX_ERRORS 25

static i2c_master_dev_handle_t dev;
// Bring-up probe: while hold is set the task stops touching the chip, so register reads/writes
// from native_core.imu_reg() are not interleaved with FIFO reads. Release reconfigures the chip.
static volatile bool hold_request;
static volatile bool holding;
static StackType_t stack[STACK_BYTES / sizeof(StackType_t)];
static StaticTask_t task;
static portMUX_TYPE lock = portMUX_INITIALIZER_UNLOCKED;
static openmbot_imu_t published;
static imu_sample_ring_t sample_ring;
static openmbot_imu_sample_t ring_batch[FIFO_BURST_SAMPLES * FIFO_MAX_BURSTS];
static volatile uint16_t target_hz_req = OPENMBOT_IMU_ODR_HZ;
static uint16_t active_hz = 200;
static uint8_t active_dlpf = DLPF_42HZ;
static uint8_t active_poll_ms = POLL_MS;
// Wake-on-motion threshold request (mg); the task applies it, so API callers never touch the bus.
static volatile uint16_t wom_mg_req = IMU_WOM_DEFAULT_MG;
static volatile bool wom_dirty;
static bool wom_on;  // configure() enabled WOM on the chip (task-owned)
// Low-power request (power manager, before deep sleep). openmbot_imu_set_low_power() only sets
// the flag; the task applies it between cycles so callers never touch the bus.
static volatile bool low_power_req;
static volatile bool low_power_dirty;
static bool low_power;               // chip is in low power (task-owned)
static uint32_t low_power_failures;  // failed writes / PWR_MGMT_2 read-back mismatches (health)
static imu_gyro_check_t gyro_chk;    // task-owned gyro validity detector
static bool reset_req;               // next configure() soft-resets the chip first (gyro recovery)
#define GYRO_RECOVER_AFTER_US 1000000   // gyro invalid this long while delivering: reset + reconfigure
#define GYRO_RECOVER_GAP_US 5000000     // at most one recovery attempt per this interval

static esp_err_t read_raw(uint8_t reg, uint8_t *out, size_t length) {
    return i2c_master_transmit_receive(dev, &reg, 1, out, length, I2C_TIMEOUT_MS);
}

// Multi-byte read. Bursts are unreliable on this clone (docs/DRIVERS.md), so the default is byte-wise (one I2C
// transaction per byte, about 14 per FIFO packet). configure() validates bursts at boot (imu_burst_check.h):
// burst_regs for ordinary register blocks (the FIFO count, the direct-mode sample), burst_packets for FIFO
// reads (the largest validated burst, in packets; 0 = byte-wise). The FIFO port does not auto-increment.
static bool burst_regs;
static uint8_t burst_packets;
static volatile uint8_t read_mode_req = IMU_BURST_MODE_AUTO;  // native_core.imu_read_mode()
static volatile bool reconfig_req;
static imu_burst_check_t burst_chk;
static imu_burst_guard_t burst_guard;
static uint32_t guard_trips;
static uint32_t fifo_count_max;        // FIFO_COUNT high-water, bytes (the FIFO holds 1024)
static imu_fifo_stage_t fifo_stage;    // where the last FIFO bring-up attempt ended (IMU_FIFO_OK = FIFO active)
static uint16_t fifo_stage_count;      // FIFO_COUNT seen by that attempt (diagnostic)
static int64_t last_fifo_attempt_us;   // esp_timer time of the last configure() FIFO bring-up
static uint32_t fifo_retries;          // background retries from polling mode
static uint32_t fifo_attempts;         // bring-up attempts since boot (retries included)
static uint32_t read_us_avg_x16, read_us_max;  // per-packet FIFO read cost (esp_timer), exponential average x16

static esp_err_t read_regs(uint8_t reg, uint8_t *out, size_t length, bool fifo_port) {
    const bool burst = length == 1 || (fifo_port ? length <= (size_t)burst_packets * IMU_BURST_PACKET_BYTES : burst_regs);
    if (burst) {
        return read_raw(reg, out, length);
    }
    for (size_t i = 0; i < length; ++i) {
        esp_err_t error = read_raw(fifo_port ? reg : (uint8_t)(reg + i), out + i, 1);
        if (error != ESP_OK) {
            return error;
        }
    }
    return ESP_OK;
}

static esp_err_t write_reg(uint8_t reg, uint8_t value) {
    const uint8_t frame[2] = {reg, value};
    return i2c_master_transmit(dev, frame, sizeof(frame), I2C_TIMEOUT_MS);
}

static inline int16_t be16(const uint8_t *p) {
    return (int16_t)((uint16_t)p[0] << 8 | p[1]);
}

typedef struct {
    int16_t a[3], g[3];
} sample_t;

static void decode(const uint8_t *p, bool accel_first, sample_t *s) {
    const uint8_t *a = accel_first ? p : p + 8;
    const uint8_t *g = accel_first ? p + 8 : p;
    for (int i = 0; i < 3; ++i) {
        s->a[i] = be16(a + 2 * i);
        s->g[i] = be16(g + 2 * i);
    }
}

static bool one_g(const sample_t *s, float lsb_per_g) {
    const float x = s->a[0] / lsb_per_g, y = s->a[1] / lsb_per_g, z = s->a[2] / lsb_per_g;
    const float m2 = x * x + y * y + z * z;
    return m2 > 0.5f * 0.5f && m2 < 1.5f * 1.5f;  // loose: any pose, mild vibration
}

static bool accel_first;
static uint8_t mode;
static float gyro_lsb, accel_lsb;
static uint8_t who, gyro_cfg, accel_cfg;

static esp_err_t fifo_reset(void) {
    esp_err_t error = write_reg(REG_USER_CTRL, 0x04);  // FIFO_RESET
    return error != ESP_OK ? error : write_reg(REG_USER_CTRL, 0x40);  // FIFO_EN
}

static esp_err_t fifo_count(uint16_t *count) {
    uint8_t raw[2];
    esp_err_t error = read_regs(REG_FIFO_COUNT, raw, 2, false);
    *count = (uint16_t)((raw[0] & 0x1F) << 8 | raw[1]);
    if (error == ESP_OK && *count > fifo_count_max) {
        fifo_count_max = *count;
    }
    return error;
}

// Writes the three thresholds, then enables the interrupt bits and the intel comparator.
// Best effort: a chip that rejects it still delivers the FIFO.
static esp_err_t wom_apply(uint16_t mg) {
    const uint8_t reg = imu_wom_mg_to_reg(mg);
    esp_err_t error;
    if ((error = write_reg(IMU_WOM_THR_X, reg)) != ESP_OK
        || (error = write_reg(IMU_WOM_THR_Y, reg)) != ESP_OK
        || (error = write_reg(IMU_WOM_THR_Z, reg)) != ESP_OK
        || (error = write_reg(IMU_WOM_INT_ENABLE, IMU_WOM_BITS)) != ESP_OK
        || (error = write_reg(IMU_WOM_INTEL_CTRL, IMU_WOM_INTEL_ON)) != ESP_OK) {
        return error;
    }
    return ESP_OK;
}

// Boot self-check of FIFO bursts (imu_burst_check.h): byte-wise and burst reads of consecutive packets must form
// one sane, continuous stream. Runs inside configure(), FIFO mode only; sets burst_packets (0 = byte-wise).
static void validate_burst(void) {
    imu_burst_check_init(&burst_chk);
    burst_packets = 0;
    if (mode != IMU_MODE_FIFO) {
        burst_chk.verdict = IMU_BURST_FAIL;
        burst_chk.reason = IMU_BURST_NO_FIFO;
        burst_packets = imu_burst_packets_to_use((imu_burst_mode_t)read_mode_req, &burst_chk);
        return;
    }
    if (read_mode_req == IMU_BURST_MODE_AUTO) {
        uint8_t bytewise[IMU_BURST_MAX_PACKETS * IMU_BURST_PACKET_BYTES];
        uint8_t burst[IMU_BURST_MAX_PACKETS * IMU_BURST_PACKET_BYTES];
        for (int guard = 0; burst_chk.verdict == IMU_BURST_PENDING && guard < 4 * IMU_BURST_PAIRS_PER_RUNG; ++guard) {
            const size_t n = burst_chk.rung_packets, bytes_n = n * IMU_BURST_PACKET_BYTES;
            uint16_t count = 0;
            if (fifo_reset() != ESP_OK) {
                imu_burst_finish_failed(&burst_chk, IMU_BURST_READ_ERROR);
                break;
            }
            vTaskDelay(pdMS_TO_TICKS((2 * n + 1) * 5 + 5));  // 2n packets at 200 Hz, plus margin
            if (fifo_count(&count) != ESP_OK || count < 2 * bytes_n || count >= FIFO_OVERFLOW_BYTES) {
                imu_burst_finish_failed(&burst_chk, IMU_BURST_READ_ERROR);
                break;
            }
            // Byte-wise first (burst_packets is 0 here), then the same amount as one transaction.
            esp_err_t error = read_regs(REG_FIFO_RW, bytewise, bytes_n, true);
            if (error == ESP_OK) {
                error = read_raw(REG_FIFO_RW, burst, bytes_n);
            }
            if (error != ESP_OK || fifo_count(&count) != ESP_OK) {
                imu_burst_finish_failed(&burst_chk, IMU_BURST_READ_ERROR);
                break;
            }
            imu_burst_check_pair(&burst_chk, bytewise, burst, count, accel_first, accel_lsb);
        }
        if (burst_chk.verdict == IMU_BURST_PENDING) {
            imu_burst_finish_failed(&burst_chk, IMU_BURST_READ_ERROR);
        }
    }
    burst_packets = imu_burst_packets_to_use((imu_burst_mode_t)read_mode_req, &burst_chk);
    if (fifo_reset() != ESP_OK) {
        burst_packets = 0;
    }
}

// Reads `samples` packets from the FIFO: bursts of the validated size, else byte-wise. Updates the per-packet
// read cost and watches the temperature continuity of burst data (a shifted burst turns bursts off again).
static esp_err_t read_fifo(uint8_t *raw, size_t samples) {
    const int64_t start_us = esp_timer_get_time();
    esp_err_t error = ESP_OK;
    size_t done = 0;
    while (done < samples && error == ESP_OK) {
        const size_t chunk = imu_fifo_chunk(samples - done, burst_packets);
        error = read_regs(REG_FIFO_RW, raw + done * FIFO_SAMPLE_BYTES, chunk * FIFO_SAMPLE_BYTES, true);
        done += chunk;
    }
    const uint32_t per_packet_us = (uint32_t)((esp_timer_get_time() - start_us) / (int64_t)(samples ? samples : 1));
    read_us_avg_x16 = read_us_avg_x16 ? read_us_avg_x16 - read_us_avg_x16 / 16 + per_packet_us : per_packet_us * 16;
    if (per_packet_us > read_us_max) {
        read_us_max = per_packet_us;
    }
    if (error == ESP_OK && burst_packets) {
        for (size_t i = 0; i < samples; ++i) {
            if (imu_burst_guard_packet(&burst_guard, raw + i * FIFO_SAMPLE_BYTES)) {
                burst_packets = imu_fifo_burst_in_use(burst_packets, true);  // bursts misbehave in use: byte-wise from now on, drop this batch
                burst_chk.reason = IMU_BURST_NOT_CONTINUOUS;
                ++guard_trips;
                if (active_hz > 200u) {
                    reconfig_req = true;  // drop back to safe 200 Hz ODR when falling back to byte-wise I2C
                }
                return ESP_ERR_INVALID_RESPONSE;
            }
        }
    }
    return error;
}

// FIFO bring-up probe: enable accel + gyro XYZ (FIFO_EN 0x78), let it fill and decode the first packet. Sets
// `mode` to FIFO (and accel_first) on success; fifo_stage records where a failure ended it.
static void fifo_bring_up(void) {
    mode = IMU_MODE_DIRECT;
    fifo_stage = IMU_FIFO_EN_WRITE_FAILED;
    fifo_stage_count = 0;
    if (write_reg(REG_FIFO_EN, 0x78) != ESP_OK || fifo_reset() != ESP_OK) {
        return;
    }
    vTaskDelay(pdMS_TO_TICKS(100));
    uint16_t count = 0;
    if (fifo_count(&count) != ESP_OK) {
        fifo_stage = IMU_FIFO_COUNT_ERROR;
        return;
    }
    fifo_stage_count = count;
    if (count < FIFO_SAMPLE_BYTES || count >= FIFO_OVERFLOW_BYTES) {
        fifo_stage = count < FIFO_SAMPLE_BYTES ? IMU_FIFO_COUNT_LOW : IMU_FIFO_COUNT_OVER;
        return;
    }
    // Decide the on-chip order (accel then gyro per the register map, else swapped).
    uint8_t head[FIFO_SAMPLE_BYTES];
    sample_t s;
    if (fifo_reset() != ESP_OK) {
        fifo_stage = IMU_FIFO_EN_WRITE_FAILED;
        return;
    }
    vTaskDelay(pdMS_TO_TICKS(30));
    if (fifo_count(&count) != ESP_OK) {
        fifo_stage = IMU_FIFO_COUNT_ERROR;
        return;
    }
    fifo_stage_count = count;
    if (count < FIFO_SAMPLE_BYTES) {
        fifo_stage = IMU_FIFO_COUNT_LOW;
        return;
    }
    if (read_regs(REG_FIFO_RW, head, FIFO_SAMPLE_BYTES, true) != ESP_OK) {
        fifo_stage = IMU_FIFO_HEAD_READ_FAILED;
        return;
    }
    decode(head, true, &s);
    if (one_g(&s, accel_lsb)) {
        accel_first = true;
    } else {
        decode(head, false, &s);
        if (!one_g(&s, accel_lsb)) {
            fifo_stage = IMU_FIFO_NOT_ONE_G;
            return;
        }
        accel_first = false;
    }
    mode = IMU_MODE_FIFO;
    fifo_stage = IMU_FIFO_OK;
}

// Chip registers up to the FIFO probe. `reset` issues DEVICE_RESET first (restores every register, including the
// gyro standby bits and any wake-on-motion state the chip kept across a soft reboot or an earlier configure()).
static esp_err_t bring_up(bool reset) {
    esp_err_t error;
    ++fifo_attempts;
    if (reset) {
        write_reg(REG_PWR_MGMT_1, 0x80);
        vTaskDelay(pdMS_TO_TICKS(100));
    }
    if ((error = write_reg(REG_PWR_MGMT_1, 0x01)) != ESP_OK) {  // wake, clock = PLL gyro X
        return error;
    }
    // PWR_MGMT_2 must be cleared explicitly: the chip stays powered across the ESP32 deep sleep and
    // keeps the low-power value 0x07 (gyro in standby) written by the power manager's quiesce, so
    // after the reboot the gyro delivered a constant full-scale triple (and PLL gyro X had no clock).
    {
        uint8_t pwr2 = 0xFF;
        if ((error = write_reg(REG_PWR_MGMT_2, 0x00)) != ESP_OK) {
            return error;
        }
        if (read_raw(REG_PWR_MGMT_2, &pwr2, 1) != ESP_OK || pwr2 != 0x00) {
            ++low_power_failures;  // visible in health; the gyro validity check still guards the data
        }
    }
    // Wake-on-motion stays armed in the chip across a reconfiguration and across the ESP32 reboot. Disarm it
    // while the FIFO is brought up (wom_apply() arms it again at the end of configure()).
    write_reg(IMU_WOM_INT_ENABLE, 0x00);
    write_reg(IMU_WOM_INTEL_CTRL, 0x00);
    write_reg(REG_USER_CTRL, 0x00);  // FIFO off and not in reset: fifo_reset() starts from a known state
    vTaskDelay(pdMS_TO_TICKS(50));
    if ((error = write_reg(REG_SMPLRT_DIV, SMPLRT_DIV_200HZ)) != ESP_OK
        || (error = write_reg(REG_CONFIG, DLPF_42HZ)) != ESP_OK
        || (error = write_reg(REG_GYRO_CONFIG, GYRO_FS_500DPS)) != ESP_OK
        || (error = write_reg(REG_ACCEL_CONFIG, imu_accel_fs_to_reg(OPENMBOT_IMU_ACCEL_FS_G))) != ESP_OK
        || (error = write_reg(REG_FIFO_EN, 0x00)) != ESP_OK) {
        return error;
    }
    // Derive the scales from the read-back, not from what was written (clone chips differ).
    if ((error = read_raw(REG_GYRO_CONFIG, &gyro_cfg, 1)) != ESP_OK
        || (error = read_raw(REG_ACCEL_CONFIG, &accel_cfg, 1)) != ESP_OK) {
        return error;
    }
    gyro_lsb = 131.0f / (float)(1 << ((gyro_cfg >> 3) & 3));
    accel_lsb = imu_accel_reg_to_lsb(accel_cfg);
    // Register-block bursts against byte-wise reads of the same block (accel is noisy: ~37 mg tolerance).
    uint8_t burst[6], bytes[6];
    if ((error = read_raw(REG_ACCEL_XOUT, burst, 6)) != ESP_OK) {
        return error;
    }
    for (int i = 0; i < 6; ++i) {
        if ((error = read_raw(REG_ACCEL_XOUT + i, &bytes[i], 1)) != ESP_OK) {
            return error;
        }
    }
    const int tol = imu_accel_regs_match_tol_counts(accel_lsb);
    bool regs_match = true;
    for (int i = 0; i < 3; ++i) {
        int diff = be16(burst + 2 * i) - be16(bytes + 2 * i);
        if (diff > tol || diff < -tol) {
            regs_match = false;
        }
    }
    burst_regs = read_mode_req == IMU_BURST_MODE_BURST || (read_mode_req == IMU_BURST_MODE_AUTO && regs_match);
    imu_gyro_check_reset(&gyro_chk);
    fifo_bring_up();
    return ESP_OK;
}

// Runs once (and after repeated I2C errors, probe holds, low-power exits and the gyro recovery). Returns ESP_OK when
// a mode is selected. FIFO mode is the goal every time: a bring-up that ends without it is repeated after a
// DEVICE_RESET (imu_fifo_policy.h) before the driver settles for the 100 Hz register polling.
static esp_err_t configure(void) {
    esp_err_t error;
    burst_regs = false;
    burst_packets = 0;
    imu_burst_check_init(&burst_chk);
    imu_burst_guard_t clean = {0};
    burst_guard = clean;
    if ((error = read_raw(REG_WHO_AM_I, &who, 1)) != ESP_OK) {
        return error;
    }
    for (unsigned attempt = 0;; ++attempt) {
        const bool reset = imu_fifo_attempt_resets(attempt, reset_req);
        reset_req = false;
        if ((error = bring_up(reset)) != ESP_OK) {
            return error;
        }
        if (!imu_fifo_another_attempt(attempt + 1, mode == IMU_MODE_FIFO, low_power)) {
            break;
        }
    }
    last_fifo_attempt_us = esp_timer_get_time();
    validate_burst();
    active_hz = 200u;
    active_dlpf = DLPF_42HZ;
    active_poll_ms = POLL_MS;
    if (mode == IMU_MODE_FIFO) {
        // Apply burst-aware ODR + matched low-delay DLPF once burst validation succeeded.
        const uint16_t next_hz = imu_rate_effective_hz(target_hz_req, burst_packets);
        const uint8_t next_dlpf = imu_rate_to_dlpf(next_hz);
        if (next_hz != 200u) {
            if (write_reg(REG_SMPLRT_DIV, imu_rate_to_smplrt_div(next_hz)) == ESP_OK
                && write_reg(REG_CONFIG, next_dlpf) == ESP_OK) {
                active_hz = next_hz;
                active_dlpf = next_dlpf;
            }
        }
        active_poll_ms = (uint8_t)imu_rate_poll_ms(active_hz, burst_packets);
    }
    wom_on = wom_apply(wom_mg_req) == ESP_OK;
    wom_dirty = false;
    uint8_t stale;
    read_raw(IMU_WOM_INT_STATUS, &stale, 1);  // drop anything latched before WOM was armed
    if (mode == IMU_MODE_FIFO) {
        return fifo_reset();
    }
    write_reg(REG_FIFO_EN, 0x00);
    write_reg(REG_USER_CTRL, 0x04);
    return ESP_OK;
}

typedef struct {
    int64_t n, ax, ay, az, gx, gy, gz;
    sample_t last;
    int64_t newest_ns;  // reconstructed time of the newest sample (0 = none)
} batch_t;

static inline void add(batch_t *b, const sample_t *s) {
    ++b->n;
    b->ax += s->a[0]; b->ay += s->a[1]; b->az += s->a[2];
    b->gx += s->g[0]; b->gy += s->g[1]; b->gz += s->g[2];
    b->last = *s;
    imu_gyro_check_feed(&gyro_chk, s->a, s->g);
}

static void imu_task(void *arg) {
    (void)arg;
#ifdef CONFIG_PM_ENABLE
    // The automatic light sleep stops the APB clock and breaks I2C mid-transfer: hold this
    // lock for each FIFO read cycle (one acquire/release pair per cycle, not per byte).
    esp_pm_lock_handle_t pm_lock;
    esp_pm_lock_create(ESP_PM_NO_LIGHT_SLEEP, 0, "imu", &pm_lock);
#endif
    uint32_t errors_in_row = 0;
    uint32_t window_count = 0;
    int64_t window_start = 0;
    int64_t gyro_invalid_since = 0, last_recover = -GYRO_RECOVER_GAP_US;
    bool soft_retry = false;
    int64_t retry_not_before_us = 0;
    openmbot_imu_t state = {0};
    imu_clock_t clock;
    imu_clock_init(&clock, imu_rate_to_period_ns(200u));
    imu_sample_ring_init(&sample_ring);
    int64_t last_wom_poll_us = 0;
    for (;;) {
        // Wait for the board_io bus, then bring the chip up; retry every 2 s.
        void *bus = NULL;
        while ((bus = board_io_bus()) == NULL) {
            vTaskDelay(pdMS_TO_TICKS(50));
        }
        if (dev == NULL) {
            const i2c_device_config_t config = {
                .dev_addr_length = I2C_ADDR_BIT_LEN_7, .device_address = ADDR_IMU, .scl_speed_hz = I2C_HZ,
            };
            if (i2c_master_bus_add_device((i2c_master_bus_handle_t)bus, &config, &dev) != ESP_OK) {
                dev = NULL;
                ++state.i2c_errors;
                vTaskDelay(pdMS_TO_TICKS(2000));
                continue;
            }
        }
        if (configure() != ESP_OK) {
            ++state.i2c_errors;
            state.ok = false;
            state.gyro_valid = false;
            portENTER_CRITICAL(&lock);
            published = state;
            portEXIT_CRITICAL(&lock);
            vTaskDelay(pdMS_TO_TICKS(2000));
            continue;
        }
        low_power_dirty = low_power_req;  // a reconfigure (e.g. after a probe hold) re-applies the request
        state.ok = true;
        state.mode = mode;
        state.burst = burst_packets != 0;
        state.burst_packets = burst_packets;
        state.read_mode_req = read_mode_req;
        state.burst_verdict = (uint8_t)burst_chk.verdict;
        state.burst_reason = (uint8_t)burst_chk.reason;
        state.burst_pairs = burst_chk.pairs_total;
        state.burst_max_accel_step = burst_chk.max_accel_step;
        state.burst_max_gyro_step = burst_chk.max_gyro_step;
        state.burst_max_temp_step = burst_chk.max_temp_step;
        state.who_am_i = who;
        state.gyro_cfg = gyro_cfg;
        state.accel_cfg = accel_cfg;
        state.gyro_lsb_per_dps = gyro_lsb;
        state.accel_lsb_per_g = accel_lsb;
        state.target_hz = target_hz_req;
        state.active_hz = active_hz;
        state.dlpf = active_dlpf;
        state.poll_ms = active_poll_ms;
        state.rate_hz = mode == IMU_MODE_FIFO ? imu_rate_nominal_hz(active_hz) : DIRECT_RATE_HZ;
        state.fifo_stage = (uint8_t)fifo_stage;
        state.fifo_stage_count = fifo_stage_count;
        state.fifo_attempts = fifo_attempts;
        state.fifo_retries = fifo_retries;
        window_start = esp_timer_get_time();
        window_count = state.count;
        imu_clock_init(&clock, imu_rate_to_period_ns(active_hz));
        errors_in_row = 0;
        TickType_t release = xTaskGetTickCount();
        while (errors_in_row < MAX_ERRORS) {
            if (reconfig_req) {
                reconfig_req = false;
                break;  // new read mode: reconfigure (and re-validate bursts)
            }
            if (hold_request) {
                holding = true;
                while (hold_request) {
                    vTaskDelay(pdMS_TO_TICKS(10));
                }
                holding = false;
                imu_clock_gap(&clock);
                break;  // reconfigure: the probe may have changed registers
            }
            if (low_power_dirty) {  // applied between cycles, never from the caller's task
                low_power_dirty = false;
                if (low_power_req && !low_power) {
                    // Gyro off, FIFO off, accel kept with wake-on-motion armed; the cycle below
                    // then polls only INT_STATUS every LOW_POWER_POLL_MS.
                    uint8_t readback = 0;
                    if (write_reg(REG_PWR_MGMT_2, PWR_MGMT_2_LOW_POWER) == ESP_OK
                        && write_reg(REG_FIFO_EN, 0x00) == ESP_OK
                        && write_reg(IMU_WOM_INTEL_CTRL, IMU_WOM_INTEL_ON) == ESP_OK
                        && write_reg(IMU_WOM_INT_ENABLE, IMU_WOM_BITS) == ESP_OK
                        && read_raw(REG_PWR_MGMT_2, &readback, 1) == ESP_OK
                        && readback == PWR_MGMT_2_LOW_POWER) {
                        low_power = true;
                    } else {
                        ++low_power_failures;
                    }
                } else if (!low_power_req && low_power) {
                    low_power = false;
                    if (configure() != ESP_OK) {  // leaving low power restores the active-rate FIFO
                        ++state.i2c_errors;
                        break;  // reconfigure from the outer loop
                    }
                    imu_clock_init(&clock, imu_rate_to_period_ns(active_hz));
                }
            }
            const int64_t retry_now_us = esp_timer_get_time();
            if (imu_fifo_background_retry_due(mode == IMU_MODE_FIFO, low_power, hold_request, retry_now_us,
                                              last_fifo_attempt_us, fifo_retries, retry_not_before_us)) {
                #if OPENMBOT_MAVLINK
                // A healthy direct-read stream is more useful than a planned reset while
                // someone is receiving pose data. Actual gyro recovery still runs below.
                const bool preserve_stream = state.gyro_valid && openmbot_mavlink_health().peer;
                #else
                const bool preserve_stream = false;
                #endif
                if (preserve_stream) {
                    retry_not_before_us = retry_now_us + IMU_FIFO_PEER_RECHECK_US;
                } else {
                    ++fifo_retries;
                    reset_req = true;
                    soft_retry = true;
                    break;
                }
            }
            const TickType_t period = pdMS_TO_TICKS(low_power ? LOW_POWER_POLL_MS
                : (mode == IMU_MODE_FIFO ? (uint32_t)active_poll_ms : DIRECT_POLL_MS));
            if (!xTaskDelayUntil(&release, period)) {
                release = xTaskGetTickCount();
            }
#ifdef CONFIG_PM_ENABLE
            esp_pm_lock_acquire(pm_lock);
#endif
            batch_t batch = {0};
            size_t ring_n = 0;
            const int64_t dlpf_delay = mode == IMU_MODE_FIFO ? (int64_t)imu_dlpf_delay_us[active_dlpf] : 0;
            bool failed = false;
            if (mode == IMU_MODE_FIFO) {
                for (int burst = 0; burst < FIFO_MAX_BURSTS && !failed; ++burst) {
                    uint16_t count;
                    const int64_t count_start_us = esp_timer_get_time();
                    const esp_err_t count_error = fifo_count(&count);
                    // The chip latches FIFO_COUNT in the middle of this transfer.
                    const int64_t t_ref_us = (count_start_us + esp_timer_get_time()) / 2;
                    if (count_error != ESP_OK) {
                        imu_clock_gap(&clock);
                        failed = true;
                        break;
                    }
                    if (count >= FIFO_OVERFLOW_BYTES) {
                        ++state.fifo_overflows;
                        imu_clock_gap(&clock);
                        failed = fifo_reset() != ESP_OK;
                        break;
                    }
                    size_t samples = count / FIFO_SAMPLE_BYTES;
                    if (samples == 0) {
                        if (count != 0) {  // partial sample only: realign
                            ++state.fifo_misaligned;
                            imu_clock_gap(&clock);
                            failed = fifo_reset() != ESP_OK;
                        }
                        break;
                    }
                    if (samples > FIFO_BURST_SAMPLES) {
                        samples = FIFO_BURST_SAMPLES;
                    }
                    uint8_t raw[FIFO_BURST_SAMPLES * FIFO_SAMPLE_BYTES];
                    if (read_fifo(raw, samples) != ESP_OK) {
                        imu_clock_gap(&clock);
                        failed = true;
                        break;
                    }
                    batch.newest_ns = imu_clock_batch(&clock, t_ref_us * 1000, (uint32_t)samples,
                        (uint32_t)(count / FIFO_SAMPLE_BYTES - samples));
                    for (size_t i = 0; i < samples; ++i) {
                        sample_t s;
                        decode(raw + i * FIFO_SAMPLE_BYTES, accel_first, &s);
                        add(&batch, &s);
                        if (ring_n < FIFO_BURST_SAMPLES * FIFO_MAX_BURSTS) {
                            const int64_t s_us = imu_clock_sample_ns(&clock, (uint32_t)(samples - 1u - i)) / 1000 - dlpf_delay;
                            ring_batch[ring_n++] = (openmbot_imu_sample_t){
                                s_us, s.a[0], s.a[1], s.a[2], s.g[0], s.g[1], s.g[2],
                            };
                        }
                    }
                    if (count % FIFO_SAMPLE_BYTES != 0) {  // slipped by a byte: drop and realign
                        ++state.fifo_misaligned;
                        imu_clock_gap(&clock);
                        failed = fifo_reset() != ESP_OK;
                        break;
                    }
                    if (count - samples * FIFO_SAMPLE_BYTES < FIFO_SAMPLE_BYTES) {
                        break;
                    }
                }
            } else {
                uint8_t raw[14];
                sample_t s;
                const int64_t read_start_us = esp_timer_get_time();
                if (read_regs(REG_ACCEL_XOUT, raw, 14, false) != ESP_OK) {
                    failed = true;
                } else {
                    // Direct mode: the registers hold the newest sample, latched at the transfer start.
                    batch.newest_ns = (read_start_us + stamp_i2c_us(14) / 2) * 1000;
                    for (int i = 0; i < 3; ++i) {
                        s.a[i] = be16(raw + 2 * i);
                        s.g[i] = be16(raw + 8 + 2 * i);
                    }
                    add(&batch, &s);
                    ring_batch[ring_n++] = (openmbot_imu_sample_t){
                        batch.newest_ns / 1000, s.a[0], s.a[1], s.a[2], s.g[0], s.g[1], s.g[2],
                    };
                }
            }
            // WOM: single-byte INT_STATUS read throttled to 20 Hz in active mode (4x faster than
            // the 200 ms WOM debounce) to avoid redundant I2C traffic at 500..1000 Hz FIFO drain.
            if (!failed && wom_on) {
                const int64_t wom_now_us = esp_timer_get_time();
                if (low_power || wom_dirty || wom_now_us - last_wom_poll_us >= IMU_WOM_POLL_US) {
                    last_wom_poll_us = wom_now_us;
                    uint8_t status;
                    if (read_raw(IMU_WOM_INT_STATUS, &status, 1) == ESP_OK) {
                        const uint8_t axes = imu_wom_axes(status);
                        const int64_t event_us = esp_timer_get_time();
                        if (axes != 0 && imu_wom_accept(event_us, state.wom_last_us)) {
                            ++state.wom_count;
                            state.wom_last_us = event_us;
                            state.wom_axes = axes;
                        }
                    }
                    if (wom_dirty) {
                        wom_dirty = false;
                        wom_apply(wom_mg_req);
                    }
                }
            }
#ifdef CONFIG_PM_ENABLE
            esp_pm_lock_release(pm_lock);  // one release per read cycle (paired with the acquire above)
#endif
            state.read_us = read_us_avg_x16 / 16;  // task-owned counters, published with the rest of the state
            state.read_us_max = read_us_max;
            state.burst_guard_trips = guard_trips;
            state.burst = burst_packets != 0;  // a guard trip turns bursts off while running
            state.burst_packets = burst_packets;
            state.burst_reason = (uint8_t)burst_chk.reason;
            state.fifo_count_max = fifo_count_max;
            state.wom_mg = (uint16_t)imu_wom_reg_to_mg(imu_wom_mg_to_reg(wom_mg_req));
            errors_in_row = failed ? errors_in_row + 1 : 0;
            if (failed) {
                ++state.i2c_errors;
            }
            const int64_t now = esp_timer_get_time();
            if (low_power) {  // gyro is off: nothing it reports is valid
                imu_gyro_check_reset(&gyro_chk);
            }
            state.gyro_valid = gyro_chk.valid && !low_power;
            state.gyro_bad = gyro_chk.bad_total;
            if (state.gyro_valid || low_power) {
                gyro_invalid_since = 0;
            } else if (batch.n > 0 && gyro_invalid_since == 0) {
                gyro_invalid_since = now;
            }
            if (gyro_invalid_since != 0 && now - gyro_invalid_since >= GYRO_RECOVER_AFTER_US
                && now - last_recover >= GYRO_RECOVER_GAP_US) {
                last_recover = now;
                gyro_invalid_since = 0;
                reset_req = true;
                state.gyro_valid = false;
                portENTER_CRITICAL(&lock);
                published = state;
                portEXIT_CRITICAL(&lock);
                break;  // outer loop: reset and reconfigure
            }
            if (batch.n > 0) {
                state.count += (uint32_t)batch.n;
                state.sum_ax += batch.ax; state.sum_ay += batch.ay; state.sum_az += batch.az;
                state.sum_gx += batch.gx; state.sum_gy += batch.gy; state.sum_gz += batch.gz;
                state.ax = batch.last.a[0]; state.ay = batch.last.a[1]; state.az = batch.last.a[2];
                state.gx = batch.last.g[0]; state.gy = batch.last.g[1]; state.gz = batch.last.g[2];
                state.last_us = now;
                state.sample_us = batch.newest_ns / 1000 - dlpf_delay;
                state.period_ns = mode == IMU_MODE_FIFO ? clock.period_ns : 10000000;
                state.clock_clamps = clock.clamp_hi + clock.clamp_lo;
                state.stamp_jitter_us = (uint32_t)(clock.jitter_ns / 1000);
            }
            if (now - window_start >= 1000000) {
                const float measured = (float)(state.count - window_count) * 1e6f / (float)(now - window_start);
                const float nominal = mode == IMU_MODE_FIFO ? imu_rate_nominal_hz(active_hz) : DIRECT_RATE_HZ;
                state.rate_hz = measured;
                // The fusion integrates with this rate; keep it sane around the active nominal ODR.
                if (measured < 0.5f * nominal || measured > 1.5f * nominal) {
                    state.rate_hz = nominal;
                }
                window_count = state.count;
                window_start = now;
            }
            state.target_hz = target_hz_req;
            state.active_hz = active_hz;
            state.dlpf = active_dlpf;
            state.poll_ms = active_poll_ms;
            portENTER_CRITICAL(&lock);
            state.ring_seq = imu_sample_ring_push_batch(&sample_ring, ring_batch, ring_n);
            published = state;
            portEXIT_CRITICAL(&lock);
        }
        if (soft_retry) {  // a planned FIFO retry, not an error: reconfigure at once
            soft_retry = false;
            continue;
        }
        ++state.reinits;
        state.ok = false;
        state.gyro_valid = false;
        vTaskDelay(pdMS_TO_TICKS(500));
    }
}

// Read-mode override for the probe: 0 auto (validate, burst only if it validates), 1 byte-wise, 2 burst
// without validation, -1 only reads. Takes effect after the task reconfigures (within about a second).
int openmbot_imu_read_mode(int mode) {
    if (mode >= IMU_BURST_MODE_AUTO && mode <= IMU_BURST_MODE_BURST && mode != read_mode_req) {
        read_mode_req = (uint8_t)mode;
        reconfig_req = true;
    }
    return read_mode_req;
}

int openmbot_imu_set_rate_hz(int hz) {
    if (hz > 0) {
        const uint16_t snapped = imu_rate_snap_hz(hz);
        if (snapped != target_hz_req) {
            target_hz_req = snapped;
            reconfig_req = true;
        }
    }
    return (int)target_hz_req;
}

size_t openmbot_imu_drain(uint32_t *cursor, openmbot_imu_sample_t *out, size_t max_samples) {
    portENTER_CRITICAL(&lock);
    const size_t n = imu_sample_ring_drain(&sample_ring, cursor, out, max_samples);
    portEXIT_CRITICAL(&lock);
    return n;
}

bool openmbot_imu_hold(bool on) {
    hold_request = on;
    for (int waited = 0; on && !holding && waited < 500; waited += 10) {
        vTaskDelay(pdMS_TO_TICKS(10));
    }
    return on ? holding : true;
}

esp_err_t openmbot_imu_reg_read(uint8_t reg, uint8_t *out, size_t length) {
    if (!holding || dev == NULL) {
        return ESP_ERR_INVALID_STATE;
    }
    return read_raw(reg, out, length);
}

esp_err_t openmbot_imu_reg_write(uint8_t reg, uint8_t value) {
    if (!holding || dev == NULL) {
        return ESP_ERR_INVALID_STATE;
    }
    return write_reg(reg, value);
}

uint16_t openmbot_imu_wom_threshold(int mg) {
    if (mg > 0) {
        wom_mg_req = (uint16_t)imu_wom_reg_to_mg(imu_wom_mg_to_reg((uint32_t)mg));
        wom_dirty = true;
    }
    return wom_mg_req;
}

void openmbot_imu_set_low_power(bool on) {
    low_power_req = on;
    low_power_dirty = true;  // request flag only: the IMU task applies it between cycles
}

// Full chip reset for the hardware reset sequence: the task reconfigures after the hold with reset_req
// set (PWR_MGMT_1 = 0x80, 100 ms wait, PWR_MGMT_2 cleared, 200 Hz FIFO). True when the chip delivers again.
bool openmbot_imu_device_reset(void) {
    low_power_req = false;
    low_power_dirty = false;
    reset_req = true;
    if (!openmbot_imu_hold(true)) {
        reset_req = false;
        openmbot_imu_hold(false);
        return false;
    }
    openmbot_imu_hold(false);  // the task breaks out of its cycle and reconfigures
    for (int waited = 0; reset_req && waited < 2000; waited += 20) {
        vTaskDelay(pdMS_TO_TICKS(20));
    }
    for (int waited = 0; waited < 1000; waited += 20) {
        if (!reset_req && openmbot_imu_read().ok) {
            return true;
        }
        vTaskDelay(pdMS_TO_TICKS(20));
    }
    return false;
}

bool openmbot_imu_low_power_active(void) {
    return low_power;
}

void openmbot_imu_start(void) {
    // Priority 4 on CPU1 (matches board_io, above audio/MicroPython, off CPU0 motion/acquire).
    xTaskCreateStaticPinnedToCore(imu_task, "core_imu", sizeof(stack), NULL, 4, stack, &task, 1);
}

openmbot_imu_t openmbot_imu_read(void) {
    portENTER_CRITICAL(&lock);
    const openmbot_imu_t copy = published;
    portEXIT_CRITICAL(&lock);
    return copy;
}
