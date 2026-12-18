/* SPDX-License-Identifier: MIT */
// Raw IMU capture ring for the supervised impact session (docs/CONTACT.md "Capture"). Opt-in with OPENMBOT_CONTACT. Pure C, portable: the platform
// glue attaches the storage (PSRAM on the robot), the IMU task is the only writer, the Link task only reads, and only while no motion lease
// is active. Nothing here blocks, allocates or logs.
//
// One 40-byte record per IMU sample (200 Hz): the raw chip counts and the device time before any aggregation, plus the context the detector
// used for that sample. A trigger (a contact event, or a host mark) freezes [-1 s, +1 s] around it into one of CAP_SLOTS fixed slots so the
// ring can keep overwriting.
#pragma once

#include <stdbool.h>
#include <stdint.h>

enum {
    CAP_REC_BYTES = 40,
    CAP_SLOTS = 4,
    CAP_PRE = 200,                 // 1 s at 200 Hz before the trigger sample
    CAP_POST = 200,                // 1 s after
    CAP_WIN = CAP_PRE + CAP_POST,
    CAP_RING_DEFAULT = 9000,       // 45 s at 200 Hz, 360 000 bytes
    CAP_READ_MAX = 24,             // records per read reply (960 bytes)
    CAP_READ_HEADER = 10,          // reply header: flags u8, n u8, index u32, slot identity (trigger seq) u32
    CAP_COPY_PER_SAMPLE = 8,       // at most this many records of a frozen window's pre-trigger part are copied per IMU sample
    CAP_MARGIN = 64,               // a ring read must stay this many records behind the writer
    CAP_SRC_WORDS = 13,            // cap_source_t as u32 words in the info
    CAP_IMU_SNAPS = 3,             // cap_imu_info_t snapshots: before the FIFO probe, after the last probe, after the first failed probe since boot
    CAP_IMU_REGS = 16,             // registers per snapshot (imu.c diag_regs)
    CAP_IMU_BYTES = 16 + 2 * 2 + 12 * 4 + CAP_IMU_SNAPS * (8 + CAP_IMU_REGS) + 16,
    CAP_INFO_BYTES = 4 + 4 * 4 + 5 * 4 + 8 + 16 + CAP_SLOTS * 20 + 14 * 4 + CAP_SRC_WORDS * 4 + CAP_IMU_BYTES,
};

// cap_rec_t.flags
enum { CAP_F_UP_VALID = 1, CAP_F_WHEEL_FRESH = 2, CAP_F_CLIPPED = 4, CAP_F_EVENT = 8, CAP_F_MARK = 16,
    CAP_F_DIRECT = 32 };  // CAP_F_DIRECT: the sample came from a direct register read (device time of that read), not from the FIFO; absent = FIFO
// trigger kinds
enum { CAP_KIND_EVENT = 1, CAP_KIND_MARK = 2 };
// read status flags
enum { CAP_R_OVERWRITTEN = 1, CAP_R_UNAVAILABLE = 2 };
// attach status (info byte 3): 1 = capturing
enum { CAP_ATTACH_NONE = 0, CAP_ATTACH_OK = 1, CAP_ATTACH_NO_RING = 2, CAP_ATTACH_NO_WINDOWS = 3, CAP_ATTACH_BAD_CAPACITY = 4 };

typedef struct __attribute__((packed)) {
    int64_t t_us;                  // device clock (esp_timer) of the sample
    int16_t a[3], g[3];            // raw chip counts
    int16_t cmd_v_mms, cmd_w_mrads;
    int16_t wheel_v_mms, wheel_w_mrads;
    uint16_t sonar_mm, sonar_age_ms;  // 0 mm = no echo; age saturates at 65535
    int16_t up[3];                 // gravity-up vector in the body frame, 1/16384
    uint8_t flags, kind;           // CAP_F_*, kind of the trigger when CAP_F_EVENT or CAP_F_MARK
} cap_rec_t;

typedef char cap_rec_size_must_be_40[sizeof(cap_rec_t) == CAP_REC_BYTES ? 1 : -1];

typedef struct {
    uint32_t records;              // written since boot (the ring's absolute index of the next sample)
    uint32_t capacity;
    uint32_t clipped;
    uint32_t triggers, trigger_dropped, slot_overwrites;
    uint32_t marks;
} cap_stats_t;

// Timing evidence published with the capture info (docs/CONTACT.md "Capture"). Cycle counts are in the platform's tick unit (tick_hz).
typedef struct {
    uint32_t tick_hz;
    uint32_t push_max_ticks, trigger_last_ticks, trigger_max_ticks;   // per-sample producer cost, and the cost of a sample that triggers a freeze
    uint32_t copy_max_records;                                        // most records copied by one push (bounded by CAP_COPY_PER_SAMPLE)
    uint32_t bursts, burst_dt_min_us, burst_dt_max_us, burst_dt_mean_us;  // FIFO burst arrival interval (device clock of the newest sample)
    int32_t stamp_err_min_us, stamp_err_max_us;                       // burst stamp against the sample grid before the slew
    uint32_t stamp_err_abs_mean_us, samples, resyncs;
} cap_timing_t;

// Acquisition source evidence of the feed (docs/CONTACT.md "Direct mode"). Rates are millihertz measured on the device clock over the last full
// second of that source's samples; 0 = none yet. Gaps are intervals between direct reads, never interpolated.
enum { CAP_SRC_NONE = 0, CAP_SRC_FIFO = 1, CAP_SRC_DIRECT = 2 };
typedef struct {
    uint32_t current;              // CAP_SRC_*
    uint32_t fifo_samples, direct_samples, mode_switches;
    uint32_t last_switch_ms;       // device time (ms, low 32 bits) of the first sample after the last switch; 0 = none
    uint32_t direct_gaps;          // direct intervals above 15 ms (a read was late or lost)
    uint32_t direct_big_gaps;      // direct intervals above 50 ms (the detector restarts)
    uint32_t direct_nonmonotonic;  // direct reads stamped at or before the previous one
    uint32_t direct_dt_min_us, direct_dt_max_us, direct_dt_mean_us;
    uint32_t direct_rate_mhz, fifo_rate_mhz;
} cap_source_t;

// Retry state of the driver's background FIFO retry (cap_imu_info_t.retry_state).
enum { CAP_RETRY_NONE = 0, CAP_RETRY_LOW_POWER, CAP_RETRY_HELD, CAP_RETRY_DEFERRED_PEER, CAP_RETRY_NOW, CAP_RETRY_WAITING };

typedef struct {
    uint16_t attempt, ok_mask;     // FIFO bring-up attempt number (0 = empty slot) and the bit of every register whose read succeeded
    uint32_t t_ms;                 // device time (ms) the snapshot was taken at
    uint8_t reg[CAP_IMU_REGS];
} cap_imu_snap_t;

// IMU bring-up and mode status (read-only diagnostics, filled by drivers/imu.c). mode: 0 none, 1 FIFO, 2 direct register reads.
typedef struct {
    uint8_t mode, fifo_stage, check_verdict, check_reason, burst_packets, read_mode_req, gyro_valid, retry_state;
    uint8_t who_am_i, gyro_cfg, accel_cfg, low_power, direct_burst_regs, head_valid, rsv[2];
    uint16_t fifo_stage_count, fifo_count_max;
    uint32_t fifo_attempts, fifo_retries, fifo_deferrals, retry_in_ms, last_attempt_age_ms, i2c_errors, reinits, configure_failures;
    int32_t last_i2c_error;
    uint32_t last_i2c_reg, configured_rate_mhz, driver_rate_mhz;
    cap_imu_snap_t snap[CAP_IMU_SNAPS];
    uint8_t head[16];              // first FIFO packet of the last probe that read one (14 bytes + 2 pad)
} cap_imu_info_t;

// Platform: hand over the storage once, before the IMU task runs. ring: capacity records, slots: CAP_SLOTS * CAP_WIN records. Either NULL (an allocation
// failed) or too small a ring leaves the capture detached with a status in the info; the caller then frees what it allocated. tick: monotonic counter
// read around each push (the CPU cycle counter on the robot), tick_hz its rate; NULL = no timing.
void contact_capture_attach(cap_rec_t *ring, uint32_t capacity, cap_rec_t *slots, uint32_t (*tick)(void), uint32_t tick_hz);
bool contact_capture_attached(void);
uint8_t contact_capture_attach_status(void);
// IMU task: one sample. trigger = 0 none, else CAP_KIND_*. A pending host mark turns into a trigger on this sample.
void contact_capture_push(const cap_rec_t *proto, int64_t t_us, const int16_t a[3], const int16_t g[3], uint8_t flags, uint8_t trigger);

// Any task: ask the producer to freeze a window at its next sample.
void contact_capture_request_mark(void);
cap_stats_t contact_capture_stats(void);

// Reader (Link task), only while disarmed. Fills CAP_INFO_BYTES, little endian; returns the length.
uint32_t contact_capture_info(uint8_t *out, int64_t now_us, const uint8_t sha16[16], const cap_timing_t *feed_timing, const cap_source_t *source,
    const cap_imu_info_t *imu);
// buffer 0 = the ring (index = absolute record index), 1..CAP_SLOTS = a frozen window (index within the window).
// Copies up to max_n records into out (n * CAP_REC_BYTES) and returns the number copied; *flags gets CAP_R_*. For a window, expect_seq must be the
// identity (trigger sequence) the reader saw in the info: a window that was reused since reads as CAP_R_OVERWRITTEN, and *seq returns the identity
// of the window the records came from (0 for the ring).
uint32_t contact_capture_read(uint8_t buffer, uint32_t index, uint32_t max_n, uint32_t expect_seq, uint8_t *out, uint8_t *flags, uint32_t *seq);

// Export gate: true when the Link task may serve ring or slot reads (no motion lease, nothing driving).
bool contact_capture_export_allowed(bool lease_active, bool driving);
