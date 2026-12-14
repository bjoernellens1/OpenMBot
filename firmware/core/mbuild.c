/* SPDX-License-Identifier: MIT */

#include <math.h>
#include <string.h>

#include "driver/uart.h"
#include "esp_timer.h"
#include "sdkconfig.h"

#include "mbuild.h"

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

    float centimeters;
    memcpy(&centimeters, &bits, sizeof(centimeters));
    if (centimeters == 300.0f) {
        return MBUILD_NO_ECHO;
    }
    if (!(centimeters >= 3.0f && centimeters < 300.0f)) {
        return MBUILD_MISSED;
    }
    // Match ESP32 MicroPython: multiply in binary32, then round ties to even.
    int32_t mm = (int32_t)nearbyintf(centimeters * 10.0f);
    reply->wire_value = mm < 3000 ? mm : 2999;
    return MBUILD_SAMPLE;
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
    if (uart_flush_input(MBUILD_UART) != ESP_OK
            || uart_write_bytes(MBUILD_UART, query->bytes, query->request_length)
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
