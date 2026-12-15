/* SPDX-License-Identifier: MIT */
#include <string.h>

#include "esp_heap_caps.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/idf_additions.h"
#include "freertos/task.h"
#include "py/objint.h"
#include "py/runtime.h"

#include "core_state.h"
#include "debug_gates.h"
#include "history.h"
#include "native_link.h"

enum {
    RECORDS = 4096,
    FAULTS = 32,
    PAGE = 8,
    PERIOD_US = 20000,
    STACK_BYTES = 4096,
    REC_GAP = 1 << 4,
    REC_LINK_DROP = 1 << 5,
};
enum { UNAVAILABLE, FRESH, STALE, NO_ECHO };

typedef struct {
    uint64_t time_us;
    uint64_t slot;
    uint32_t sequences[MBUILD_SENSOR_COUNT];
    int32_t values[MBUILD_SENSOR_COUNT];
    uint16_t ages_ms[MBUILD_SENSOR_COUNT];
    uint16_t status;
    uint16_t faults;
    uint32_t link_rx_drops;
} record_t;

_Static_assert(MBUILD_SENSOR_COUNT == 4 && sizeof(record_t) == 64, "recording format v1");

static portMUX_TYPE lock = portMUX_INITIALIZER_UNLOCKED;
static StaticTask_t task;
// The stack lives in PSRAM (internal-RAM audit, docs/MEMORY.md): this task only copies snapshots into the PSRAM
// ring, calls no flash, NVS or OTA code and owns no DMA buffer, so it may run while the cache is busy.
// Needs CONFIG_FREERTOS_TASK_CREATE_ALLOW_EXT_MEM (boards/sdkconfig.openmbot-connected).
static StackType_t *stack;
static record_t *records;
static record_t *faults;  // the FAULTS records behind the ring, same PSRAM allocation
static uint64_t written;
static uint64_t missed;
static uint64_t faults_written;
static bool available;

static void record_task(void *arg) {
    int64_t due = esp_timer_get_time();
    uint64_t slot = 0;
    unsigned stale_before = 0;
    openmbot_link_health_t link_before = {0};
    for (;;) {
        if (!debug_gate_open(DEBUG_GATE_RECORDER)) {
            vTaskDelay(pdMS_TO_TICKS(50));
            due = esp_timer_get_time();
            continue;
        }
        int64_t now = esp_timer_get_time();
        if (now < due) {
            vTaskDelay(pdMS_TO_TICKS((due - now) / 1000) + 1);
            continue;
        }
        uint64_t skipped = (now - due) / PERIOD_US;
        slot += skipped;
        due += (skipped + 1) * PERIOD_US;

        core_sample_t samples[MBUILD_SENSOR_COUNT];
        openmbot_core_snapshot(MBUILD_BATTERY, MBUILD_SENSOR_COUNT, samples);
        now = esp_timer_get_time();
        record_t record = {.time_us = now, .slot = slot++};
        unsigned stale = 0;
        for (unsigned i = 0; i < MBUILD_SENSOR_COUNT; ++i) {
            const core_sample_t *sample = &samples[i];
            unsigned state = UNAVAILABLE;
            record.sequences[i] = sample->sequence;
            record.values[i] = sample->wire_value;
            record.ages_ms[i] = UINT16_MAX;
            if (sample->receipt_us) {
                uint64_t age_ms = (now - sample->receipt_us) / 1000;
                record.ages_ms[i] = age_ms < UINT16_MAX ? age_ms : UINT16_MAX - 1;
                if (!openmbot_core_sample_current(i, sample, now) || sample->result == MBUILD_MISSED) {
                    state = STALE;
                    stale |= 1U << i;
                } else {
                    state = sample->result == MBUILD_NO_ECHO ? NO_ECHO : FRESH;
                }
            }
            record.status |= state << (2 * i);
        }
        record.faults = stale & ~stale_before;
        stale_before = stale;
        if (skipped) {
            record.faults |= REC_GAP;
        }
        openmbot_link_health_t link = openmbot_link_health();
        if (link.rx_drops != link_before.rx_drops || link.tx_drops != link_before.tx_drops) {
            record.faults |= REC_LINK_DROP;
        }
        record.link_rx_drops = link.rx_drops;
        link_before = link;

        portENTER_CRITICAL(&lock);
        records[written++ % RECORDS] = record;
        missed += skipped;
        if (record.faults) {
            faults[faults_written++ % FAULTS] = record;
        }
        portEXIT_CRITICAL(&lock);
        openmbot_history_tick(record.slot, due - PERIOD_US, samples);
        #if OPENMBOT_SIM_RECORDING_TEST_DELAY
        // Keep the delayed sample inside the window of the wrap witness.
        if (written == 1200) {
            vTaskDelay(pdMS_TO_TICKS(140));
        }
        #endif
    }
}

void openmbot_recording_start(void) {
    size_t bytes = (RECORDS + FAULTS) * sizeof(record_t);
    #if OPENMBOT_SIM_RECORDING_ALLOC_FAIL
    bytes = heap_caps_get_largest_free_block(MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT) + 1;
    #endif
    records = heap_caps_malloc(bytes, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (records == NULL) {
        return;
    }
    faults = records + RECORDS;
    openmbot_history_start();
    stack = heap_caps_malloc(STACK_BYTES, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (stack == NULL) {
        stack = heap_caps_malloc(STACK_BYTES, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    }
    if (stack == NULL || xTaskCreateStaticPinnedToCore(record_task, "core_record", STACK_BYTES / sizeof(StackType_t),
            NULL, 2, stack, &task, 0) == NULL) {
        heap_caps_free(records);
        records = NULL;
        return;
    }
    available = true;
}

static mp_obj_t recording_status(void) {
    portENTER_CRITICAL(&lock);
    uint64_t end = written;
    uint64_t gaps = missed;
    uint64_t fault_end = faults_written;
    portEXIT_CRITICAL(&lock);
    mp_obj_t items[] = {
        MP_OBJ_NEW_SMALL_INT(1),
        mp_obj_new_bool(available),
        MP_OBJ_NEW_SMALL_INT(RECORDS),
        mp_obj_new_int_from_ull(end),
        mp_obj_new_int_from_ull(gaps),
        MP_OBJ_NEW_SMALL_INT(FAULTS),
        mp_obj_new_int_from_ull(fault_end),
    };
    return mp_obj_new_tuple(MP_ARRAY_SIZE(items), items);
}
static MP_DEFINE_CONST_FUN_OBJ_0(recording_status_obj, recording_status);

static mp_obj_t recording_page(mp_obj_t first_obj, mp_obj_t limit_obj, mp_obj_t faults_obj) {
    if (!openmbot_link_maintenance) {
        mp_raise_msg(&mp_type_RuntimeError, MP_ERROR_TEXT("recording export requires Link maintenance"));
    }
    if (!available) {
        mp_raise_msg(&mp_type_RuntimeError, MP_ERROR_TEXT("recording is unavailable"));
    }
    mp_int_t limit = mp_obj_get_int(limit_obj);
    if (!mp_obj_is_int(first_obj) || limit < 1 || limit > PAGE) {
        mp_raise_ValueError(MP_ERROR_TEXT("expected an unsigned cursor and page size 1 to 8"));
    }
    uint64_t first;
    mp_obj_int_to_bytes(first_obj, sizeof(first), (byte *)&first, false, false, true);
    const bool tail = mp_obj_is_true(faults_obj);
    record_t page[PAGE];
    record_t *ring = tail ? faults : records;
    size_t capacity = tail ? FAULTS : RECORDS;
    portENTER_CRITICAL(&lock);
    uint64_t end = tail ? faults_written : written;
    uint64_t oldest = end > capacity ? end - capacity : 0;
    uint64_t actual = first < oldest ? oldest : first;
    size_t copied = 0;
    while (copied < (size_t)limit && actual + copied < end) {
        page[copied] = ring[(actual + copied) % capacity];
        ++copied;
    }
    portEXIT_CRITICAL(&lock);
    if (first > end) {
        mp_raise_ValueError(MP_ERROR_TEXT("cursor is ahead of recording"));
    }
    mp_obj_t items[] = {
        mp_obj_new_int_from_ull(actual),
        mp_obj_new_bytes((byte *)page, copied * sizeof(record_t)),
    };
    return mp_obj_new_tuple(MP_ARRAY_SIZE(items), items);
}
static MP_DEFINE_CONST_FUN_OBJ_3(recording_page_obj, recording_page);

static const mp_rom_map_elem_t recording_globals[] = {
    { MP_ROM_QSTR(MP_QSTR___name__), MP_ROM_QSTR(MP_QSTR_native_recording) },
    { MP_ROM_QSTR(MP_QSTR_status), MP_ROM_PTR(&recording_status_obj) },
    { MP_ROM_QSTR(MP_QSTR_page), MP_ROM_PTR(&recording_page_obj) },
};
static MP_DEFINE_CONST_DICT(recording_dict, recording_globals);
const mp_obj_module_t native_recording_module = {
    .base = { &mp_type_module },
    .globals = (mp_obj_dict_t *)&recording_dict,
};
MP_REGISTER_MODULE(MP_QSTR_native_recording, native_recording_module);
