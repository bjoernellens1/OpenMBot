/* SPDX-License-Identifier: MIT */

#include <math.h>
#include <string.h>

#include "driver/uart.h"
#include "esp_timer.h"
#include "sdkconfig.h"

#include "mbuild.h"
#include "mbuild_frames.h"
#include "drivers.h"
#include "quad_color.h"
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

// Pushed frames (report mode): the same parser serves every module that pushes.
static mbuild_stream_t push_stream;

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

static bool push_listening(void) {
    return (g_ultrasonic.block != 0 && g_ultrasonic.mode != MBUILD_REPORT_OFF) || g_quad_color.block != 0;
}

static void ingest_body(const uint8_t *body, size_t length, int64_t now_us) {
    if (!ultrasonic_on_frame(&g_ultrasonic, body, length, now_us)) {
        quad_color_on_frame(&g_quad_color, body, length, now_us);
    }
}

// Parse whatever the UART already holds (pushed frames) instead of flushing it. Bounded:
// the RX ring is MBUILD_RX_CAPACITY bytes. No allocation.
static void drain_pushes(void) {
    uint8_t chunk[32];
    for (unsigned pass = 0; pass < MBUILD_RX_CAPACITY / sizeof(chunk) + 1; ++pass) {
        int count = uart_read_bytes(MBUILD_UART, chunk, sizeof(chunk), 0);
        if (count <= 0) {
            break;
        }
        int64_t now_us = esp_timer_get_time();
        for (int i = 0; i < count; ++i) {
            if (mbuild_stream_feed(&push_stream, chunk[i])) {
                ingest_body(push_stream.body, push_stream.length, now_us);
            }
        }
    }
}

void mbuild_service_pushes(void) {
    if (push_listening()) {
        drain_pushes();
    }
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
            if (used > 1) {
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
            if (!ask_frame(frame, length, reply, sizeof(reply), esp_timer_get_time() + 25000)) {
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
                    && reply[1] == 0x63 && reply[2] == 0x0f && reply[3] == 0x01) {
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
                    && reply[1] == 0x63 && reply[2] == 0x20 && reply[3] == 0x04) {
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
    return error;
}

static mbuild_result_t decode_payload(mbuild_sensor_t sensor, const uint8_t *payload,
                                     mbuild_reply_t *reply) {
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
        reply->wire_value = (int32_t)nearbyintf(volts * 1000.0f); // millivolts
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
        reply->wire_value = degrees;
        reply->angle_rad = (float)degrees * 0.017453292519943295f;
        return MBUILD_SAMPLE;
    }

    int32_t millimeters;
    mbuild_result_t result = mbuild_decode_sonar(groups, &millimeters);
    if (result == MBUILD_SAMPLE) {
        reply->wire_value = millimeters;
    }
    return result;
}

bool mbuild_write_motor(const uint8_t *frame, size_t length) {
    return uart_write_bytes(MBUILD_UART, frame, length) == (int)length;
}

bool mbuild_write_frame(const uint8_t *frame, size_t length) {
    return uart_write_bytes(MBUILD_UART, frame, length) == (int)length;
}

size_t mbuild_probe(const uint8_t *frame, size_t length, uint8_t *out, size_t capacity, int64_t deadline_us) {
    if (uart_flush_input(MBUILD_UART) != ESP_OK
            || uart_write_bytes(MBUILD_UART, frame, length) != (int)length) {
        return 0;
    }
    size_t used = 0;
    while (used < capacity && esp_timer_get_time() < deadline_us) {
        int count = uart_read_bytes(MBUILD_UART, out + used, capacity - used, 1);
        if (count > 0) {
            used += (size_t)count;
        }
    }
    return used;
}

mbuild_result_t mbuild_read(mbuild_sensor_t sensor, int64_t deadline_us, mbuild_reply_t *reply) {
    const query_t *query = &queries[sensor];
    query_t sonar = queries[sensor];
    if (sensor == MBUILD_SONAR && sonar_block > 1) {
        // Poll the ultrasonic block found at boot instead of the hard-coded block 1.
        sonar.bytes[1] = sonar_block;
        sonar.bytes[5] = frame_checksum(sonar.bytes + 1, 4);
        query = &sonar;
    }
    if (push_listening()) {
        drain_pushes();  // keep pushed frames; a flush would drop them
    } else if (uart_flush_input(MBUILD_UART) != ESP_OK) {
        return MBUILD_MISSED;
    }
    if (uart_write_bytes(MBUILD_UART, query->bytes, query->request_length)
            != query->request_length) {
        return MBUILD_MISSED;
    }

    uint8_t body[11]; // Four header bytes, up to six payload bytes, checksum.
    const size_t body_length = 4 + query->payload_length + 1;
    size_t length = 0;
    bool in_frame = false;
    while (reply->examined < MBUILD_RX_CAPACITY && esp_timer_get_time() < deadline_us) {
        #if CONFIG_FREERTOS_GENERATE_RUN_TIME_STATS
        size_t buffered;
        if (uart_get_buffered_data_len(MBUILD_UART, &buffered) == ESP_OK
                && buffered > reply->max_rx_buffered) {
            reply->max_rx_buffered = buffered;
        }
        #endif

        uint8_t byte;
        int count = uart_read_bytes(MBUILD_UART, &byte, 1, 1);
        int64_t now = esp_timer_get_time();
        if (count < 0 || now >= deadline_us) {
            break;
        }
        if (count == 0) {
            continue;
        }
        ++reply->examined;
        if (byte == 0xf0) {
            in_frame = true;
            length = 0;
        } else if (in_frame && byte == 0xf7) {
            in_frame = false;
            if (length != body_length || memcmp(body, query->bytes + 1, 4) != 0) {
                if (length >= 5 && push_listening() && body[length - 1] == (frame_checksum(body, length - 1))) {
                    ingest_body(body, length, now);  // another module's pushed frame
                }
                continue;
            }
            unsigned checksum = 0;
            for (size_t i = 0; i < length - 1; ++i) {
                checksum += body[i];
            }
            if (body[length - 1] == (checksum & 0x7f)) {
                mbuild_result_t result = decode_payload(sensor, body + 4, reply);
                if (result != MBUILD_MISSED) {
                    reply->receipt_us = now;
                    return result;
                }
            }
        } else if (in_frame && byte < 0x80 && length < body_length) {
            body[length++] = byte;
        } else {
            in_frame = false;
        }
    }
    #if CONFIG_FREERTOS_GENERATE_RUN_TIME_STATS
    bool encoder = sensor == MBUILD_LEFT_ENCODER || sensor == MBUILD_RIGHT_ENCODER;
    reply->partial_frame = in_frame && length >= 4 && memcmp(body, query->bytes + 1, 4) == 0
        && (!encoder || (length >= 5 && body[4] == sensor - MBUILD_LEFT_ENCODER));
    #endif
    return MBUILD_MISSED;
}
