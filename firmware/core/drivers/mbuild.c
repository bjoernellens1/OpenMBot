/* SPDX-License-Identifier: MIT */

#include <math.h>
#include <string.h>

#include "driver/uart.h"
#ifdef CONFIG_PM_ENABLE
#include "esp_pm.h"
#endif
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "sdkconfig.h"

#include "mbuild.h"
#include "mbuild_engine.h"
#include "mbuild_frames.h"
#include "mbuild_schedule.h"
#include "drivers.h"
#include "quad_color.h"
#include "../stamp.h"
#include "ultrasonic.h"

#define MBUILD_UART UART_NUM_2

typedef struct {
    uint8_t bytes[8];
    uint8_t request_length;
    uint8_t payload_length;
} query_t;

/* Same wire contract as the read-only Link fixture and its virtual peer. */
static const query_t queries[MBUILD_SENSOR_COUNT] = {
    [MBUILD_BATTERY] = {{0xf0, 0x01, 0x67, 0x07, 0x71, 0x60, 0xf7}, 7, 5}, // power_get_battery_voltage
    [MBUILD_LEFT_ENCODER] = {{0xf0, 0x01, 0x67, 0x07, 0x1a, 0x01, 0x0a, 0xf7}, 8, 6},
    [MBUILD_RIGHT_ENCODER] = {{0xf0, 0x01, 0x67, 0x07, 0x1a, 0x02, 0x0b, 0xf7}, 8, 6},
    [MBUILD_SONAR] = {{0xf0, 0x01, 0x63, 0x0f, 0x01, 0x74, 0xf7}, 7, 5},
};

// Boot discovery state (see mbuild_enumerate); measured on the robot, docs/LED.md.
static mbuild_module_t discovered[MBUILD_ENUM_MAX];
static size_t discovered_count;
static uint8_t sonar_block;  // 0 = not found; the sonar poll then keeps block 1.

static uint8_t frame_checksum(const uint8_t *body, size_t length) {
    unsigned checksum = 0;
    for (size_t i = 0; i < length; ++i) {
        checksum += body[i];
    }
    return (uint8_t)(checksum & 0x7f);
}

bool mbuild_parse_assign_reply(const uint8_t *frame, size_t length, uint16_t *type, uint8_t *block) {
    if (length != 7 || frame[0] != 0xf0 || frame[6] != 0xf7 || frame[2] != 0x10
            || frame[1] == 0 || frame[1] >= 0x80
            || frame[3] >= 0x80 || frame[4] >= 0x80
            || frame[5] != frame_checksum(frame + 1, 4)) {
        return false;
    }
    *type = (uint16_t)((frame[3] << 8) | frame[4]);
    *block = frame[1];
    return true;
}

// Scan captured bytes for whole assign_id reply frames and record them in the table
// (at most capacity entries); returns how many were written. Mirrored by
// tests/test_mbuild_enum.py.
static size_t parse_assign_burst(const uint8_t *buf, size_t length,
                                 mbuild_module_t *table, size_t capacity) {
    size_t found = 0;
    size_t i = 0;
    while (i + 6 < length) {
        if (buf[i] != 0xf0) {
            ++i;
            continue;
        }
        size_t j = i + 1;
        while (j < length && buf[j] != 0xf0 && buf[j] != 0xf7 && buf[j] < 0x80) {
            ++j;
        }
        if (j < length && buf[j] == 0xf7 && j - i - 1 == 5 && found < capacity) {
            uint16_t type;
            uint8_t block;
            if (mbuild_parse_assign_reply(buf + i, j - i + 1, &type, &block)) {
                table[found].type = type;
                table[found].block = block;
                ++found;
            }
        }
        i = j + 1;
    }
    return found;
}

// first_byte_us: back-dated arrival of the frame's first byte (pushed frames are stamped there).
static void ingest_body(const uint8_t *body, size_t length, int64_t now_us, int64_t first_byte_us) {
    if (!ultrasonic_on_frame(&g_ultrasonic, body, length, now_us, first_byte_us)) {
        quad_color_on_frame(&g_quad_color, body, length, now_us, first_byte_us);
    }
}

// Pipelined engine (mbuild_engine.c): one request per sensor slot, replies matched by header. The
// schedule table and policy live in mbuild_schedule.h (shared with the host schedule test).
enum { MAX_OUTSTANDING = MBUILD_SCHED_MAX_OUTSTANDING };
_Static_assert((int)MBUILD_BATTERY == (int)MBUILD_SCHED_BATTERY && (int)MBUILD_LEFT_ENCODER == (int)MBUILD_SCHED_LEFT
    && (int)MBUILD_RIGHT_ENCODER == (int)MBUILD_SCHED_RIGHT && (int)MBUILD_SONAR == (int)MBUILD_SCHED_SONAR
    && (int)MBUILD_SENSOR_COUNT == (int)MBUILD_SCHED_POWER, "slot order of mbuild_schedule.h");
static mbuild_engine_t engine;

// Shield power getters: engine slot MBUILD_SENSOR_COUNT cycles through these commands (one request at a time,
// no allocation; replies land in power_raw under the drivers lock). Only the physical profile has the shield.
#define POWER_SLOT MBUILD_SENSOR_COUNT
static const struct {
    uint8_t cmd, length;
} power_getters[MBUILD_POWER_GETTERS] = {{117, 1}, {118, 1}, {119, 1}, {120, 1}, {121, 1}, {123, 3}};
static mbuild_power_raw_t power_raw;
static uint8_t power_index;

static void power_select(unsigned index) {
    power_index = (uint8_t)(index % MBUILD_POWER_GETTERS);
    engine.slot[POWER_SLOT].header[3] = power_getters[power_index].cmd;
    engine.slot[POWER_SLOT].body_length = (uint8_t)(4 + power_getters[power_index].length + 1);
}

static void power_advance(bool replied, const uint8_t *payload) {
    drivers_lock();
    mbuild_power_getter_t *getter = &power_raw.getter[power_index];
    if (replied) {
        memcpy(getter->value, payload, getter->length);
        getter->receipt_us = esp_timer_get_time();
        ++getter->replies;
    } else {
        ++getter->misses;
    }
    drivers_unlock();
    power_select(power_index + 1u);
}

void mbuild_power_raw(mbuild_power_raw_t *out) {
    drivers_lock();
    *out = power_raw;
    drivers_unlock();
}

static mbuild_stream_t rx_stream;  // every received byte goes through this one parser
static bool engine_ready;
static mbuild_bus_t bus_published;
static int64_t bus_published_us;
#define BUS_PUBLISH_INTERVAL_US 100000  // 10 Hz bus snapshot: avoids per-poll spinlock copy on CPU0

// Light-sleep safety: the automatic light sleep stops the APB clock, which breaks UART2
// (mBuild bus at 921600) mid-transfer and loses bytes that arrive while the chip sleeps.
// Hold ESP_PM_NO_LIGHT_SLEEP while requests are outstanding (or a fast push-mode module is
// streaming) and release it once the bus is quiescent again.
#ifdef CONFIG_PM_ENABLE
static esp_pm_lock_handle_t pm_lock;
static bool pm_held;
static volatile bool push_active;  // a module in push mode with a period below 100 ms is streaming

#define PM_HOLD_AFTER_US 30000  // keep the lock this long after the last request: light-sleep wake latency would jitter the 20 ms schedule
static int64_t pm_busy_us;

static void pm_update(void) {
    const int64_t now_us = esp_timer_get_time();
    if (engine_ready && (engine.outstanding > 0 || push_active)) {
        pm_busy_us = now_us;
    }
    bool want = pm_lock != NULL && engine_ready && (now_us - pm_busy_us < PM_HOLD_AFTER_US);
    if (want && !pm_held) {
        esp_pm_lock_acquire(pm_lock);
        pm_held = true;
    } else if (!want && pm_held) {
        esp_pm_lock_release(pm_lock);
        pm_held = false;
    }
}
#endif

// Forget in-flight requests and partial frames (after a bring-up path flushed the ring).
static void engine_resync(void) {
    memset(&rx_stream, 0, sizeof(rx_stream));
    bus_published_us = 0;
    if (engine_ready) {
        mbuild_engine_reset(&engine, esp_timer_get_time());
    }
}

static void request_frame(unsigned slot, uint8_t *out, size_t *length) {
    if (slot == POWER_SLOT) {
        const uint8_t cmd = power_getters[power_index].cmd;
        const uint8_t frame[7] = {0xf0, 0x01, 0x67, 0x07, cmd, (uint8_t)((1 + 0x67 + 7 + cmd) & 0x7f), 0xf7};
        memcpy(out, frame, sizeof(frame));
        *length = sizeof(frame);
        return;
    }
    const mbuild_sensor_t sensor = (mbuild_sensor_t)slot;
    const query_t *query = &queries[sensor];
    memcpy(out, query->bytes, query->request_length);
    if (sensor == MBUILD_SONAR && sonar_block > 1) {
        // Poll the ultrasonic block found at boot instead of the hard-coded block 1.
        out[1] = sonar_block;
        out[5] = frame_checksum(out + 1, 4);
    }
    *length = query->request_length;
}

static void engine_start(int64_t now_us) {
    mbuild_engine_init(&engine, MAX_OUTSTANDING);
    for (unsigned sensor = 0; sensor < MBUILD_SENSOR_COUNT; ++sensor) {
        const query_t *query = &queries[sensor];
        bool encoder = sensor == MBUILD_LEFT_ENCODER || sensor == MBUILD_RIGHT_ENCODER;
        mbuild_engine_set_slot(&engine, sensor, query->bytes + 1, encoder ? (int8_t)(sensor - MBUILD_LEFT_ENCODER) : -1,
            (uint8_t)(4 + query->payload_length + 1), mbuild_sched[sensor].period_us, mbuild_sched[sensor].timeout_us,
            mbuild_sched[sensor].max_backoff_us,
            now_us + (sensor == MBUILD_RIGHT_ENCODER ? MBUILD_SCHED_RIGHT_PHASE_US : sensor * 3000));
    }
    #if OPENMBOT_HW
    // Disabled until the first power_select; the header is {block 1, 0x67, 0x07, cmd}.
    static const uint8_t power_header[4] = {0x01, 0x67, 0x07, 117};
    mbuild_engine_set_slot(&engine, POWER_SLOT, power_header, -1, 0, mbuild_sched[POWER_SLOT].period_us,
        mbuild_sched[POWER_SLOT].timeout_us, 0, now_us + 400000);
    power_select(power_index);
    #endif
    mbuild_schedule_policy(&engine);
    engine_ready = true;
}

static mbuild_result_t decode_payload(mbuild_sensor_t sensor, const uint8_t *payload,
                                     int32_t *wire_value, float *angle_rad);

static void add_completion(mbuild_completion_t *out, size_t capacity, size_t *count,
                           mbuild_sensor_t sensor, mbuild_result_t result, int64_t now_us,
                           int32_t wire_value, float angle_rad, int64_t stamp_us, uint32_t rtt_us) {
    if (*count < capacity) {
        out[*count] = (mbuild_completion_t){sensor, result, now_us, wire_value, angle_rad, stamp_us, rtt_us};
        ++*count;
    }
}

// Read what the UART holds (waiting up to wait_ticks for the first byte), parse it and match
// replies; everything that is not a requested reply is a push or another module's frame.
static void pump(int64_t wait_ticks, mbuild_completion_t *out, size_t capacity, size_t *count) {
    uint8_t chunk[32];
    for (unsigned pass = 0; pass < 2 * MBUILD_RX_CAPACITY / sizeof(chunk) && *count + 4 <= capacity; ++pass) {
        int got = uart_read_bytes(MBUILD_UART, chunk, pass == 0 && wait_ticks ? 1 : sizeof(chunk),
                                  pass == 0 ? (TickType_t)wait_ticks : 0);
        if (got <= 0) {
            break;
        }
        if (got == 1 && pass == 0 && wait_ticks) {
            int more = uart_read_bytes(MBUILD_UART, chunk + 1, sizeof(chunk) - 1, 0);
            got += more > 0 ? more : 0;
        }
        // Take the time and the driver's backlog at the same moment: bytes that arrived while the
        // task was not running are still buffered, and each frame is back-dated by its byte count.
        const int64_t now_us = esp_timer_get_time();
        size_t buffered = 0;
        uart_get_buffered_data_len(MBUILD_UART, &buffered);
        mbuild_engine_note_rx(&engine, (size_t)got, now_us);
        for (int i = 0; i < got; ++i) {
            if (!mbuild_stream_feed(&rx_stream, chunk[i])) {
                continue;
            }
            const int64_t first_byte_us = stamp_first_byte_us(now_us, (uint32_t)rx_stream.length + 2u,
                (uint32_t)(got - 1 - i), (uint32_t)buffered, 0);
            int slot = mbuild_engine_match(&engine, rx_stream.body, rx_stream.length, now_us);
            if (slot < 0) {
                ingest_body(rx_stream.body, rx_stream.length, now_us, first_byte_us);
                continue;
            }
            if (slot == POWER_SLOT) {
                mbuild_engine_complete(&engine, (unsigned)slot, now_us, true);
                power_advance(true, rx_stream.body + 4);
                continue;
            }
            int32_t wire_value = 0;
            float angle_rad = 0;
            mbuild_result_t result = decode_payload((mbuild_sensor_t)slot, rx_stream.body + 4, &wire_value, &angle_rad);
            const int64_t request_us = engine.slot[slot].sent_us;
            const int64_t first_us = first_byte_us < request_us ? request_us : first_byte_us;
            mbuild_engine_complete(&engine, (unsigned)slot, now_us, result != MBUILD_MISSED);
            add_completion(out, capacity, count, (mbuild_sensor_t)slot, result, now_us, wire_value, angle_rad,
                stamp_midpoint_us(request_us, first_us), stamp_rtt_us(request_us, first_us));
        }
    }
}

static void publish_bus(int64_t now_us) {
    if (bus_published_us != 0 && now_us - bus_published_us < BUS_PUBLISH_INTERVAL_US) {
        return;
    }
    bus_published_us = now_us;
    mbuild_engine_roll_rates(&engine, now_us);
    mbuild_bus_t bus = {.tx_bps = engine.tx_bps, .rx_bps = engine.rx_bps, .outstanding = engine.outstanding,
        .tx_bytes = engine.tx_bytes, .rx_bytes = engine.rx_bytes, .malformed = rx_stream.bad};
    for (unsigned i = 0; i < MBUILD_SENSOR_COUNT; ++i) {
        bus.misses += engine.slot[i].misses;
        bus.late += engine.slot[i].late;
        bus.max_latency_us[i] = engine.slot[i].max_latency_us;
        bus.sent[i] = engine.slot[i].sent;
    }
    for (unsigned wheel = 0; wheel < 2; ++wheel) {
        const mbuild_slot_t *slot = &engine.slot[MBUILD_LEFT_ENCODER + wheel];
        bus.enc_rate_mhz[wheel] = slot->rate_mhz;
        bus.enc_mean_latency_us += slot->mean_latency_us / 2;
        bus.enc_window_max_latency_us = slot->window_max_latency_us > bus.enc_window_max_latency_us
            ? slot->window_max_latency_us : bus.enc_window_max_latency_us;
        bus.enc_window_max_lag_us = slot->window_max_lag_us > bus.enc_window_max_lag_us
            ? slot->window_max_lag_us : bus.enc_window_max_lag_us;
        bus.enc_window_sent += slot->window_sent;
        bus.enc_window_misses += slot->window_misses;
        bus.enc_max_lag_us = slot->max_lag_us > bus.enc_max_lag_us ? slot->max_lag_us : bus.enc_max_lag_us;
    }
    drivers_lock();
    bus_published = bus;
    drivers_unlock();
}

mbuild_bus_t mbuild_bus(void) {
    drivers_lock();
    mbuild_bus_t copy = bus_published;
    drivers_unlock();
    return copy;
}

void mbuild_set_polled(mbuild_sensor_t sensor, bool polled) {
    if (engine_ready && sensor < MBUILD_SENSOR_COUNT) {
        mbuild_engine_enable(&engine, sensor, polled);
    }
}

void mbuild_set_power_polled(bool polled) {
#if OPENMBOT_HW
    if (engine_ready) {
        mbuild_engine_enable(&engine, POWER_SLOT, polled);
    }
#else
    (void)polled;
#endif
}

// Push-mode modules (ultrasonic / quad colour, period below 100 ms) stream frames at any
// time: keep the no-light-sleep lock held so UART2 stays on the APB clock between polls.
// TODO: call this where push mode is enabled/disabled (that state lives in ultrasonic.c /
// quad_color.c, outside the file scope of the light-sleep change).
void mbuild_set_push_active(bool active) {
#ifdef CONFIG_PM_ENABLE
    push_active = active;
    pm_update();
#else
    (void)active;
#endif
}

size_t mbuild_poll(int64_t now_us, unsigned extra_outstanding, int wait_ticks,
                   mbuild_completion_t *out, size_t capacity) {
    if (!engine_ready) {
        engine_start(now_us);
    }
    size_t count = 0;
    pump(0, out, capacity, &count);
    now_us = esp_timer_get_time();
    unsigned expired = mbuild_engine_expire(&engine, now_us);
    for (unsigned sensor = 0; sensor < MBUILD_SENSOR_COUNT; ++sensor) {
        if (expired & (1u << sensor)) {
            add_completion(out, capacity, &count, (mbuild_sensor_t)sensor, MBUILD_MISSED, now_us, 0, 0, 0, 0);
        }
    }
    if (expired & (1u << POWER_SLOT)) {
        power_advance(false, NULL);
    }
    unsigned sent = 0;
    int slot;
    while (sent < 2 && (slot = mbuild_engine_next(&engine, now_us, extra_outstanding)) >= 0) {
        uint8_t frame[8];
        size_t length;
        request_frame((unsigned)slot, frame, &length);
        mbuild_engine_sent(&engine, (unsigned)slot, now_us);
        if (uart_write_bytes(MBUILD_UART, frame, length) == (int)length) {
            mbuild_engine_note_tx(&engine, length, now_us);
        } else {
            mbuild_engine_complete(&engine, (unsigned)slot, now_us, false);
            if (slot == POWER_SLOT) {
                power_advance(false, NULL);
            } else {
                add_completion(out, capacity, &count, (mbuild_sensor_t)slot, MBUILD_MISSED, now_us, 0, 0, 0, 0);
            }
        }
        ++sent;
    }
    if (sent == 0 && count == 0 && wait_ticks > 0) {
        pump(wait_ticks, out, capacity, &count);
        now_us = esp_timer_get_time();
    }
    pm_update();  // hold while requests are outstanding; release once none are left
    publish_bus(now_us);
    return count;
}

// Send one frame and wait for a whole F0..F7 reply frame; on success the reply body
// (between the delimiters, 0xf7 appended) is in out and true is returned.
static bool ask_frame(const uint8_t *frame, size_t length, uint8_t *out, size_t capacity,
                      int64_t deadline_us) {
    if (uart_flush_input(MBUILD_UART) != ESP_OK
            || uart_write_bytes(MBUILD_UART, frame, length) != (int)length) {
        return false;
    }
    bool in_frame = false;
    size_t used = 0;
    while (esp_timer_get_time() < deadline_us) {
        uint8_t byte;
        int count = uart_read_bytes(MBUILD_UART, &byte, 1, 1);
        if (count < 0 || esp_timer_get_time() >= deadline_us) {
            break;
        }
        if (count == 0) {
            continue;
        }
        if (byte == 0xf0) {
            in_frame = true;
            used = 0;
        } else if (in_frame && byte == 0xf7) {
            in_frame = false;
            // Modules in push mode stream frames at any time: only accept a frame from the
            // block we asked (byte 1 of the request), so a pushed frame from another module
            // is not taken for our reply.
            if (used > 1 && out[0] == frame[1]) {
                out[used++] = 0xf7;
                return true;
            }
        } else if (in_frame && byte < 0x80 && used + 1 < capacity) {
            out[used++] = byte;
        } else {
            in_frame = false;
        }
    }
    return false;
}

// query_version: F0 block 12 checksum F7 (measured: f0 00 12 12 f7, f0 03 12 15 f7).
static size_t frame_query_version(uint8_t *out, uint8_t block) {
    out[0] = 0xf0;
    out[1] = block;
    out[2] = 0x12;
    out[3] = (uint8_t)((block + 0x12) & 0x7f);  // checksum: f0 03 12 15 f7 at block 3 (measured)
    out[4] = 0xf7;
    return 5;
}

void mbuild_enumerate(mbuild_module_t *table, size_t capacity) {
    if (capacity > MBUILD_ENUM_MAX) {
        capacity = MBUILD_ENUM_MAX;
    }
    static uint8_t burst[128];
    uint8_t frame[8];
    uint8_t reply[32];
    size_t found = 0;
    bool assigned = false;

    // (a) Fresh power-on: only the shield (block 1) answers and the chained modules
    // sit unassigned at block 0. Ask, then assign the chain (frame measured verbatim).
    size_t length = frame_query_version(frame, 0);
    assigned = ask_frame(frame, length, reply, sizeof(reply), esp_timer_get_time() + 60000);
    if (assigned) {
        static const uint8_t assign_id_2[6] = {0xf0, 0x00, 0x10, 0x02, 0x12, 0xf7};
        if (uart_flush_input(MBUILD_UART) == ESP_OK
                && uart_write_bytes(MBUILD_UART, assign_id_2, sizeof(assign_id_2))
                        == (int)sizeof(assign_id_2)) {
            size_t used = 0;
            int64_t deadline = esp_timer_get_time() + 150000;
            while (used < sizeof(burst) && esp_timer_get_time() < deadline) {
                int count = uart_read_bytes(MBUILD_UART, burst + used, sizeof(burst) - used, 1);
                if (count > 0) {
                    used += (size_t)count;
                }
            }
            found = parse_assign_burst(burst, used, table, capacity);
        }
    }

    if (!assigned) {
        // (b) Module addresses survive an ESP32 reset (the modules stay powered), so
        // probe the blocks they could hold and identify each answer by which
        // identification request it answers at that block.
        for (uint8_t block = 2; block <= 8 && found < capacity; ++block) {
            length = frame_query_version(frame, block);
            if (!ask_frame(frame, length, reply, sizeof(reply), esp_timer_get_time() + 80000)) {
                continue;
            }
            // Ultrasonic get_centimeter: f0 BLOCK 63 0F 01 CS F7 (measured: block 3).
            frame[1] = block;
            frame[2] = 0x63;
            frame[3] = 0x0f;
            frame[4] = 0x01;
            frame[5] = frame_checksum(frame + 1, 4);
            frame[6] = 0xf7;
            if (ask_frame(frame, 7, reply, sizeof(reply), esp_timer_get_time() + 250000)  // a range reading takes tens of ms (measured: no reply within 80 ms, reply within 250 ms)
                    && reply[1] == 0x63 && reply[2] == 0x0f) {  // any 0x630F frame (pushes included)
                table[found].type = MBUILD_TYPE_LED_ULTRASONIC;
                table[found].block = block;
                ++found;
                continue;
            }
            // Quad colour get_state: f0 BLOCK 63 20 04 CS F7 (measured: block 4).
            frame[3] = 0x20;
            frame[4] = 0x04;
            frame[5] = frame_checksum(frame + 1, 4);
            if (ask_frame(frame, 7, reply, sizeof(reply), esp_timer_get_time() + 250000)
                    && reply[1] == 0x63 && reply[2] == 0x20) {  // any 0x6320 frame (pushes included)
                table[found].type = MBUILD_TYPE_QUAD_COLOR;
                table[found].block = block;
                ++found;
            }
        }
    }

    discovered_count = found;
    for (size_t i = 0; i < found; ++i) {
        discovered[i] = table[i];
    }
    sonar_block = mbuild_block_for_type(MBUILD_TYPE_LED_ULTRASONIC);
    if (engine_ready && sonar_block > 1) {
        const uint8_t header[4] = {sonar_block, 0x63, 0x0f, 0x01};
        mbuild_engine_set_header(&engine, MBUILD_SONAR, header);
    }
    engine_resync();
    uint8_t quad_block = mbuild_block_for_type(MBUILD_TYPE_QUAD_COLOR);
    ultrasonic_set_block(&g_ultrasonic, sonar_block);
    quad_color_set_block(&g_quad_color, quad_block);
    drivers_set_present(DRV_CHAIN, found > 0, (uint8_t)found, 0);
    drivers_set_present(DRV_ULTRASONIC, sonar_block != 0, sonar_block != 0 ? sonar_block : 1, 0);
    drivers_set_present(DRV_QUAD_COLOR, quad_block != 0, quad_block, 0);
    if (found > 0) {
        drivers_note_ok(DRV_CHAIN, esp_timer_get_time());
    } else {
        drivers_note_error(DRV_CHAIN);
    }
}

// Full bus reset for the hardware reset sequence (acquisition task only). The mBuild protocol has no
// known module reset command, so "from scratch" means: drop everything received or queued, set the baud
// rate again, forget the enumeration and the in-flight requests, then enumerate again.
void mbuild_reset_bus(void) {
    uart_wait_tx_done(MBUILD_UART, pdMS_TO_TICKS(20));
    uart_flush_input(MBUILD_UART);
    uart_set_baudrate(MBUILD_UART, 921600);
    discovered_count = 0;
    sonar_block = 0;
    engine_resync();
    ultrasonic_set_block(&g_ultrasonic, 0);
    quad_color_set_block(&g_quad_color, 0);
}

// ---- shield recovery experiments (docs/POWER.md "Shield recovery"; scripts/peripheral_probe.py recover) ----
// After a plain CyberPi reboot the shield can go silent for good (field, 2026-12). Each variant tries to wake it
// and ends with query_version to blocks 0..3; the return value is the number of bytes that came back.
static uint32_t recover_rx_per_baud[MBUILD_RECOVER_BAUDS];

static uint32_t recover_query(void) {
    uint32_t total = 0;
    for (uint8_t block = 0; block <= 3; ++block) {
        uint8_t frame[8];
        uint8_t byte;
        size_t length = frame_query_version(frame, block);
        uart_flush_input(MBUILD_UART);
        uart_write_bytes(MBUILD_UART, frame, length);
        int64_t end = esp_timer_get_time() + 60000;
        while (esp_timer_get_time() < end) {
            total += uart_read_bytes(MBUILD_UART, &byte, 1, 1) > 0 ? 1u : 0u;
        }
    }
    return total;
}

static void recover_line_low(uint32_t ms) {
    uart_wait_tx_done(MBUILD_UART, pdMS_TO_TICKS(20));
    uart_set_line_inverse(MBUILD_UART, UART_SIGNAL_TXD_INV);  // an inverted idle TX is a low level: a break
    vTaskDelay(pdMS_TO_TICKS(ms));
    uart_set_line_inverse(MBUILD_UART, UART_SIGNAL_INV_DISABLE);
    vTaskDelay(pdMS_TO_TICKS(20));
}

const uint32_t *mbuild_recover_baud_rx(void) {
    return recover_rx_per_baud;
}

uint32_t mbuild_recover(int variant) {
    static const uint32_t bauds[MBUILD_RECOVER_BAUDS] = {115200, 57600, 9600, 230400, 460800, 1000000, 921600};
    uint32_t total = 0;
    memset(recover_rx_per_baud, 0, sizeof(recover_rx_per_baud));
    uart_flush_input(MBUILD_UART);
    uart_set_baudrate(MBUILD_UART, 921600);
    switch (variant) {
    case MBUILD_RECOVER_BAUD_SWEEP:  // did the shield fall back to another baud rate?
        for (unsigned i = 0; i < MBUILD_RECOVER_BAUDS; ++i) {
            uart_set_baudrate(MBUILD_UART, bauds[i]);
            recover_rx_per_baud[i] = recover_query();
            total += recover_rx_per_baud[i];
        }
        uart_set_baudrate(MBUILD_UART, 921600);
        return total;
    case MBUILD_RECOVER_BREAK:       // 30 ms break, then idle
        recover_line_low(30);
        break;
    case MBUILD_RECOVER_LONG_LOW:    // 300 ms low: a reset-length pulse
        recover_line_low(300);
        break;
    case MBUILD_RECOVER_ASSIGN: {    // the frame a fresh power-on chain answers: assign_id
        static const uint8_t assign_id_2[6] = {0xf0, 0x00, 0x10, 0x02, 0x12, 0xf7};
        uart_write_bytes(MBUILD_UART, assign_id_2, sizeof(assign_id_2));
        vTaskDelay(pdMS_TO_TICKS(150));
        break;
    }
    case MBUILD_RECOVER_IDLE:        // 500 ms of quiet, line held high
        vTaskDelay(pdMS_TO_TICKS(500));
        break;
    default:                         // MBUILD_RECOVER_PLAIN: flush and re-baud only
        break;
    }
    total = recover_query();
    recover_rx_per_baud[MBUILD_RECOVER_BAUDS - 1] = total;
    return total;
}

uint8_t mbuild_module_count(void) {
    return (uint8_t)discovered_count;
}

uint8_t mbuild_block_for_type(uint16_t type) {
    for (size_t i = 0; i < discovered_count; ++i) {
        if (discovered[i].type == type) {
            return discovered[i].block;
        }
    }
    return 0;
}

esp_err_t mbuild_init(void) {
    // Interrupt allocation happens on the task's pinned core.
    const uart_config_t config = {
        .baud_rate = 921600,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };
    esp_err_t error = uart_param_config(MBUILD_UART, &config);
    if (error == ESP_OK) {
        error = uart_set_pin(MBUILD_UART, 15, 21, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);
    }
    if (error == ESP_OK) {
        error = uart_driver_install(MBUILD_UART, MBUILD_RX_CAPACITY, 0, 0, NULL, 0);
    }
    if (error == ESP_OK) {
        // Deliver bytes to the task promptly: interrupt at 2 bytes in the FIFO (default 120) and
        // after 2 idle symbols (default 10), so a short reply reaches the ring buffer within
        // about 2 byte times instead of waiting for the FIFO to fill or a long idle timeout.
        uart_set_rx_full_threshold(MBUILD_UART, 2);
        uart_set_rx_timeout(MBUILD_UART, 2);
    }
#ifdef CONFIG_PM_ENABLE
    if (error == ESP_OK) {
        // Created once at UART init; pm_update() acquires/releases it around bus activity.
        error = esp_pm_lock_create(ESP_PM_NO_LIGHT_SLEEP, 0, "mbuild", &pm_lock);
    }
#endif
    return error;
}

static mbuild_result_t decode_payload(mbuild_sensor_t sensor, const uint8_t *payload,
                                     int32_t *wire_value, float *angle_rad) {
    bool encoder = sensor == MBUILD_LEFT_ENCODER || sensor == MBUILD_RIGHT_ENCODER;
    if (encoder && payload[0] != sensor - MBUILD_LEFT_ENCODER) {
        return MBUILD_MISSED;
    }
    const uint8_t *groups = payload + encoder;
    if (groups[4] > 0x0f) {
        return MBUILD_MISSED;
    }
    uint32_t bits = 0;
    for (unsigned group = 0; group < 5; ++group) {
        bits |= (uint32_t)groups[group] << (group * 7);
    }

    if (sensor == MBUILD_BATTERY) {
        // Seven-bit binary32 pack volts, like the sonar centimetres.
        float volts;
        memcpy(&volts, &bits, sizeof(volts));
        if (!(volts >= 2.0f && volts <= 5.5f)) {
            return MBUILD_MISSED;
        }
        *wire_value = (int32_t)nearbyintf(volts * 1000.0f); // millivolts
        return MBUILD_SAMPLE;
    }

    if (encoder) {
        // Keep the original integer exactly for the existing Link encoding.
        int32_t degrees;
        memcpy(&degrees, &bits, sizeof(degrees));
        #if OPENMBOT_MOTION
        // The physical right encoder is mirrored: report body-forward as positive.
        if (sensor == MBUILD_RIGHT_ENCODER) {
            degrees = (int32_t)(0u - (uint32_t)degrees);
        }
        #endif
        *wire_value = degrees;
        *angle_rad = (float)degrees * 0.017453292519943295f;
        return MBUILD_SAMPLE;
    }

    int32_t millimeters;
    mbuild_result_t result = mbuild_decode_sonar(groups, &millimeters);
    if (result == MBUILD_SAMPLE) {
        *wire_value = millimeters;
    }
    return result;
}

static bool write_counted(const uint8_t *frame, size_t length) {
    bool ok = uart_write_bytes(MBUILD_UART, frame, length) == (int)length;
    if (ok) {
        mbuild_engine_note_tx(&engine, length, esp_timer_get_time());
    }
    return ok;
}

bool mbuild_write_motor(const uint8_t *frame, size_t length) {
    return write_counted(frame, length);
}

bool mbuild_write_frame(const uint8_t *frame, size_t length) {
    return write_counted(frame, length);
}

// Bring-up / enumeration paths only (never the steady-state loop): they flush the receive
// ring to capture one clean reply, so every outstanding request is forgotten afterwards.
size_t mbuild_probe(const uint8_t *frame, size_t length, uint8_t *out, size_t capacity, int64_t deadline_us) {
    if (uart_flush_input(MBUILD_UART) != ESP_OK
            || uart_write_bytes(MBUILD_UART, frame, length) != (int)length) {
        engine_resync();
        return 0;
    }
    size_t used = 0;
    while (used < capacity && esp_timer_get_time() < deadline_us) {
        int count = uart_read_bytes(MBUILD_UART, out + used, capacity - used, 1);
        if (count > 0) {
            used += (size_t)count;
        }
    }
    engine_resync();
    return used;
}
