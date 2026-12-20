/* SPDX-License-Identifier: MIT */
// History v2: rolling, RAM-only, delta-compressed sensor and estimate history (docs/HISTORY.md).
// openmbot_history_tick() runs in the core_record task (recording.c, 50 Hz). It gathers integer
// snapshots only (no float, no allocation, no printf), appends at most one frame per tick to a
// 2 KiB working block and copies a sealed block into a PSRAM ring. Nothing is ever written to flash.

#include <string.h>

#include "esp_heap_caps.h"
#include "esp_rom_crc.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "py/misc.h"
#include "py/obj.h"
#include "py/objint.h"
#include "py/runtime.h"

#define HIST_CRC32(crc, data, length) esp_rom_crc32_le((crc), (data), (uint32_t)(length))
#include "history_codec.h"

#include "history.h"
#include "native_link.h"
#if OPENMBOT_SIM_MOTION || OPENMBOT_MOTION
#include "motion.h"
#endif
#if OPENMBOT_ESTIMATION
#include "estimation.h"
#endif
#if OPENMBOT_IMU
#include "imu.h"
#endif

#ifndef OPENMBOT_HISTORY_RING_BYTES
#define OPENMBOT_HISTORY_RING_BYTES (1024 * 1024)
#endif

enum {
    MIN_FREE_PSRAM = 1024 * 1024,  // always left free for everything else
    MIN_RING_BLOCKS = 16,
    BLOCKS_PER_CALL = 4,
    BATTERY_PERIOD_US = 1000000,
    IMU_MEAN_LIMIT = 1000,  // samples; beyond this (a stalled task) the latest sample is stored
};

static portMUX_TYPE lock = portMUX_INITIALIZER_UNLOCKED;
static hist_writer_t *writer;  // 2.2 KB, allocated in PSRAM by openmbot_history_start()
static uint8_t *ring;
static uint32_t ring_blocks;
static uint32_t sealed;  // blocks handed to the ring since boot (the next sequence number)
static bool available;
static size_t free_psram_after;

// Wheel setpoint last sent to the shield (native_core.c, 0.1 rpm); no float here.
static int32_t command[2];
static bool command_seen;

void openmbot_history_note_wheels(int32_t left_dec_rpm, int32_t right_dec_rpm) {
    portENTER_CRITICAL(&lock);
    command[0] = left_dec_rpm;
    command[1] = right_dec_rpm;
    command_seen = true;
    portEXIT_CRITICAL(&lock);
}

static void emit(void *context, const uint8_t *block, uint32_t seq) {
    (void)context;
    memcpy(ring + (size_t)(seq % ring_blocks) * HIST_BLOCK_BYTES, block, HIST_BLOCK_BYTES);
    portENTER_CRITICAL(&lock);
    sealed = seq + 1;
    portEXIT_CRITICAL(&lock);
}

void openmbot_history_start(void) {
    size_t bytes = OPENMBOT_HISTORY_RING_BYTES;
    const size_t free_now = heap_caps_get_free_size(MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    size_t largest = heap_caps_get_largest_free_block(MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (free_now <= MIN_FREE_PSRAM) {
        return;
    }
    if (bytes > free_now - MIN_FREE_PSRAM) {
        bytes = free_now - MIN_FREE_PSRAM;
    }
    if (bytes > largest) {
        bytes = largest;
    }
    bytes -= bytes % HIST_BLOCK_BYTES;
    if (bytes < MIN_RING_BLOCKS * HIST_BLOCK_BYTES) {
        return;
    }
    ring = heap_caps_malloc(bytes, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (ring == NULL) {
        return;
    }
    writer = heap_caps_calloc(1, sizeof(*writer), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (writer == NULL) {
        heap_caps_free(ring);
        ring = NULL;
        return;
    }
    ring_blocks = bytes / HIST_BLOCK_BYTES;
    free_psram_after = heap_caps_get_free_size(MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    hist_writer_init(writer, emit, NULL);
    available = true;
}

// Called once per 20 ms slot from core_record with the battery, left, right, sonar snapshot.
void openmbot_history_tick(uint64_t slot, int64_t tick_us, const core_sample_t samples[MBUILD_SENSOR_COUNT]) {
    if (!available) {
        return;
    }
    static uint32_t last_sequence[MBUILD_SENSOR_COUNT];
    static int64_t last_battery_us;
    static bool battery_seen;
    #if OPENMBOT_ESTIMATION
    static uint32_t last_pairs;
    #endif
    #if OPENMBOT_IMU
    static uint32_t imu_base_count;
    static int64_t imu_base[6];
    #endif
    static int32_t last_command[2];
    static bool last_command_seen;

    hist_input_t in;
    in.present = 0;

    const core_sample_t *left = &samples[MBUILD_LEFT_ENCODER - MBUILD_BATTERY];
    const core_sample_t *right = &samples[MBUILD_RIGHT_ENCODER - MBUILD_BATTERY];
    const core_sample_t *sonar = &samples[MBUILD_SONAR - MBUILD_BATTERY];
    const core_sample_t *battery = &samples[0];
    if (left->result == MBUILD_SAMPLE && right->result == MBUILD_SAMPLE
        && (left->sequence != last_sequence[MBUILD_LEFT_ENCODER] || right->sequence != last_sequence[MBUILD_RIGHT_ENCODER])) {
        in.v.enc[0] = left->wire_value;
        in.v.enc[1] = right->wire_value;
        in.present |= HIST_ENC;
    }
    last_sequence[MBUILD_LEFT_ENCODER] = left->sequence;
    last_sequence[MBUILD_RIGHT_ENCODER] = right->sequence;
    if (sonar->sequence != last_sequence[MBUILD_SONAR]
        && (sonar->result == MBUILD_SAMPLE || sonar->result == MBUILD_NO_ECHO)) {
        in.v.sonar = sonar->result == MBUILD_SAMPLE ? sonar->wire_value : -1;
        in.present |= HIST_SONAR;
    }
    last_sequence[MBUILD_SONAR] = sonar->sequence;
    if (battery->sequence != last_sequence[MBUILD_BATTERY] && battery->result == MBUILD_SAMPLE
        && (!battery_seen || tick_us - last_battery_us >= BATTERY_PERIOD_US)) {
        in.v.batt = battery->wire_value;
        in.present |= HIST_BATT;
        battery_seen = true;
        last_battery_us = tick_us;
        last_sequence[MBUILD_BATTERY] = battery->sequence;
    }

    #if OPENMBOT_IMU
    {
        const openmbot_imu_t imu = openmbot_imu_read();
        const int64_t sums[6] = {imu.sum_gx, imu.sum_gy, imu.sum_gz, imu.sum_ax, imu.sum_ay, imu.sum_az};
        const int16_t latest[6] = {imu.gx, imu.gy, imu.gz, imu.ax, imu.ay, imu.az};
        const uint32_t n = imu.count - imu_base_count;
        if (imu.ok && n > 0) {
            for (unsigned i = 0; i < 6; ++i) {
                in.v.imu[i] = n <= IMU_MEAN_LIMIT ? (int32_t)(sums[i] - imu_base[i]) / (int32_t)n : latest[i];
            }
            in.present |= HIST_IMU;
        }
        imu_base_count = imu.count;
        for (unsigned i = 0; i < 6; ++i) {
            imu_base[i] = sums[i];
        }
    }
    #endif

    #if OPENMBOT_ESTIMATION
    {
        const openmbot_pose_fixed_t pose = openmbot_estimation_pose_fixed();
        if (pose.valid && pose.pairs != last_pairs) {
            memcpy(in.v.pose, pose.field, sizeof(in.v.pose));
            in.present |= HIST_POSE;
            last_pairs = pose.pairs;
        }
    }
    #endif

    portENTER_CRITICAL(&lock);
    const bool command_known = command_seen;
    const int32_t command_now[2] = {command[0], command[1]};
    portEXIT_CRITICAL(&lock);
    if (command_known && (!last_command_seen || command_now[0] != last_command[0] || command_now[1] != last_command[1])) {
        in.v.cmd[0] = command_now[0];
        in.v.cmd[1] = command_now[1];
        in.present |= HIST_CMD;
        last_command[0] = command_now[0];
        last_command[1] = command_now[1];
        last_command_seen = true;
    }

    #if OPENMBOT_SIM_MOTION || OPENMBOT_MOTION
    {
        const openmbot_motion_status_t motion = openmbot_motion_status();
        in.v.state = (uint32_t)motion.driving | (uint32_t)motion.maintenance << 1
            | ((uint32_t)motion.owner & 3u) << 2 | (uint32_t)motion.stop << 4;
        in.present |= HIST_STATE;
    }
    #endif

    if (writer == NULL) {
        return;
    }
    hist_writer_push(writer, slot, (uint64_t)tick_us, &in);
}

// native_core.history_status() -> (version, available, block_bytes, ring_blocks, sealed_blocks,
// dropped_ticks, free_psram_bytes_after_allocation)
static mp_obj_t history_status(void) {
    portENTER_CRITICAL(&lock);
    const uint32_t end = sealed;
    portEXIT_CRITICAL(&lock);
    mp_obj_t items[] = {
        MP_OBJ_NEW_SMALL_INT(HIST_VERSION),
        mp_obj_new_bool(available),
        MP_OBJ_NEW_SMALL_INT(HIST_BLOCK_BYTES),
        mp_obj_new_int_from_uint(ring_blocks),
        mp_obj_new_int_from_uint(end),
        mp_obj_new_int_from_uint(writer != NULL ? writer->dropped : 0),
        mp_obj_new_int_from_uint(free_psram_after),
    };
    return mp_obj_new_tuple(MP_ARRAY_SIZE(items), items);
}
MP_DEFINE_CONST_FUN_OBJ_0(openmbot_history_status_obj, history_status);

// native_core.history_blocks(cursor, flush=False) -> (next_cursor, bytes): whole sealed blocks of
// HIST_BLOCK_BYTES with sequence numbers from `cursor` (clamped up to the oldest block still in the
// ring), at most four per call. flush=True asks the writer to seal the open block at its next tick
// so the newest samples show up in the following call. A block overwritten while it is being
// copied fails its CRC on the host.
static mp_obj_t history_blocks(size_t n_args, const mp_obj_t *args) {
    if (!openmbot_link_maintenance) {
        mp_raise_msg(&mp_type_RuntimeError, MP_ERROR_TEXT("history export requires Link maintenance"));
    }
    if (!available) {
        mp_raise_msg(&mp_type_RuntimeError, MP_ERROR_TEXT("history is unavailable"));
    }
    if (!mp_obj_is_int(args[0])) {
        mp_raise_ValueError(MP_ERROR_TEXT("expected an unsigned cursor"));
    }
    uint64_t cursor;
    mp_obj_int_to_bytes(args[0], sizeof(cursor), (byte *)&cursor, false, false, true);
    if (n_args > 1 && mp_obj_is_true(args[1])) {
        if (writer != NULL) {
            writer->flush = 1;
        }
    }
    portENTER_CRITICAL(&lock);
    const uint32_t end = sealed;
    portEXIT_CRITICAL(&lock);
    if (cursor > end) {
        mp_raise_ValueError(MP_ERROR_TEXT("cursor is ahead of history"));
    }
    // Keep one block of margin: the writer may be copying into the slot after the newest one.
    const uint32_t oldest = end > ring_blocks - 1 ? end - (ring_blocks - 1) : 0;
    const uint32_t first = cursor < oldest ? oldest : (uint32_t)cursor;
    uint32_t count = end - first;
    if (count > BLOCKS_PER_CALL) {
        count = BLOCKS_PER_CALL;
    }
    vstr_t out;
    vstr_init_len(&out, (size_t)count * HIST_BLOCK_BYTES);
    for (uint32_t i = 0; i < count; ++i) {
        memcpy(out.buf + (size_t)i * HIST_BLOCK_BYTES, ring + (size_t)((first + i) % ring_blocks) * HIST_BLOCK_BYTES,
            HIST_BLOCK_BYTES);
    }
    mp_obj_t items[] = {
        mp_obj_new_int_from_uint(first + count),
        mp_obj_new_bytes_from_vstr(&out),
    };
    return mp_obj_new_tuple(MP_ARRAY_SIZE(items), items);
}
MP_DEFINE_CONST_FUN_OBJ_VAR_BETWEEN(openmbot_history_blocks_obj, 1, 2, history_blocks);
