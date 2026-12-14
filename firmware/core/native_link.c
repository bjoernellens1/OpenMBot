/* SPDX-License-Identifier: MIT */

#include <string.h>

#include "esp_attr.h"
#include "esp_random.h"
#include "esp_rom_crc.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/idf_additions.h"
#include "freertos/task.h"
#include "py/mpconfig.h"
#include "py/obj.h"
#include "py/smallint.h"

#include "core_state.h"
#include "native_link.h"
#if OPENMBOT_SIM_IMU
#include <math.h>

#include "imu.h"
#endif
#if OPENMBOT_SIM_MOTION
#include "motion.h"
#endif
#if OPENMBOT_SIM_STANDBY
#include "driver/uart.h"
#include "esp_sleep.h"
#include "hal/uart_ll.h"
#endif

enum {
    LINK_VERSION = 1,
    LINK_HELLO = 1,
    LINK_PING = 2,
    LINK_STATUS = 3,
    LINK_MAINTENANCE = 4,
    LINK_READ_STATE = 5,
    #if OPENMBOT_SIM_MOTION
    LINK_ARM = 6,
    LINK_DRIVE = 7,
    LINK_STOP = 8,
    LINK_MOTION = 8,
    #endif
    LINK_REPLY = 0x80,
    #if OPENMBOT_SIM_STANDBY
    LINK_STANDBY_WITNESS = 0x70,
    WAKE_TIMER_ONLY = 0,
    WAKE_UART_WITH_TIMER = 1,
    WAKE_FALLBACK_US = 300000,
    #endif
    LINK_BATTERY = 1,
    LINK_ENCODERS = 2,
    LINK_SONAR = 4,
    #if OPENMBOT_SIM_IMU
    LINK_IMU = 16,
    LINK_IMU_NOMINAL_MPU6887 = 1,
    IMU_HEADER_BYTES = 14,
    IMU_PAYLOAD_BYTES = IMU_HEADER_BYTES + 18,
    #endif
    SESSION_BYTES = 8,
    HEADER_BYTES = 14,
    CRC_BYTES = 4,
    MAX_PAYLOAD = 32,
    MAX_FRAME = HEADER_BYTES + MAX_PAYLOAD + CRC_BYTES,
    MAX_ENCODED = MAX_FRAME + 1,
    TRANSPORT_CORE = 0,
    RX_CAPACITY = 256,
    RX_BUDGET = 128,
    STACK_BYTES = 3072,
};

_Static_assert(MAX_FRAME < 254, "Link COBS frames require at most one code per zero");
_Static_assert(RX_CAPACITY == UINT8_MAX + 1, "Link ring indices wrap at its size");

DRAM_ATTR volatile bool openmbot_link_maintenance;

static const uint8_t no_session[SESSION_BYTES];
static const uint8_t startup_delimiters[4];
static DRAM_ATTR portMUX_TYPE rx_lock = portMUX_INITIALIZER_UNLOCKED;
static DRAM_ATTR uint8_t ring[RX_CAPACITY];
static DRAM_ATTR uint8_t rx_head;
static DRAM_ATTR uint8_t rx_tail;
static DRAM_ATTR openmbot_link_health_t health;
static uint32_t vm_gc_free;

static StaticTask_t transport_task;
static StackType_t transport_stack[STACK_BYTES / sizeof(StackType_t)];

typedef struct {
    uint8_t bytes[MAX_ENCODED];
    size_t length;
    bool discard;
    uint32_t drops_seen;
    uint8_t session[SESSION_BYTES];
    uint32_t sequence;
} link_state_t;

void IRAM_ATTR openmbot_link_receive_isr(const uint8_t *bytes, size_t length) {
    portENTER_CRITICAL_ISR(&rx_lock);
    for (size_t i = 0; i < length; ++i) {
        uint8_t next = rx_head + 1;
        if (next != rx_tail) {
            ring[rx_head] = bytes[i];
            rx_head = next;
        } else {
            ++health.rx_drops;
        }
    }
    uint8_t occupied = rx_head - rx_tail;
    if (occupied > health.rx_high_water) {
        health.rx_high_water = occupied;
    }
    portEXIT_CRITICAL_ISR(&rx_lock);
}

static int read_byte(link_state_t *link) {
    portENTER_CRITICAL(&rx_lock);
    if (link->drops_seen != health.rx_drops) {
        // The delimiter preceding a drop may still be in the queue.
        // Discard the whole pending span before resynchronizing on the wire.
        rx_tail = rx_head;
        link->length = 0;
        link->discard = true;
        link->drops_seen = health.rx_drops;
    }
    int byte = rx_tail == rx_head ? -1 : ring[rx_tail++];
    portEXIT_CRITICAL(&rx_lock);
    return byte;
}

void openmbot_link_set_gc_free(size_t bytes) {
    portENTER_CRITICAL(&rx_lock);
    vm_gc_free = bytes;
    portEXIT_CRITICAL(&rx_lock);
}

static uint32_t get_gc_free(void) {
    portENTER_CRITICAL(&rx_lock);
    uint32_t bytes = vm_gc_free;
    portEXIT_CRITICAL(&rx_lock);
    return bytes;
}

openmbot_link_health_t openmbot_link_health(void) {
    portENTER_CRITICAL(&rx_lock);
    openmbot_link_health_t snapshot = health;
    portEXIT_CRITICAL(&rx_lock);
    return snapshot;
}

static uint32_t read_le32(const uint8_t *bytes) {
    return (uint32_t)bytes[0] | (uint32_t)bytes[1] << 8
        | (uint32_t)bytes[2] << 16 | (uint32_t)bytes[3] << 24;
}

static void write_le32(uint8_t *bytes, uint32_t value) {
    for (size_t i = 0; i < 4; ++i) {
        bytes[i] = value >> (8 * i);
    }
}

static uint32_t link_ticks(int64_t us) {
    return (us / 1000) & (MICROPY_PY_TIME_TICKS_PERIOD - 1);
}

static size_t decode_cobs(const uint8_t *encoded, size_t length, uint8_t *raw) {
    size_t written = 0;
    for (size_t offset = 0; offset < length;) {
        uint8_t code = encoded[offset++];
        size_t run = code - 1;
        if (run > length - offset || run > MAX_FRAME - written) {
            return 0;
        }
        memcpy(raw + written, encoded + offset, run);
        written += run;
        offset += run;
        if (offset < length) {
            if (written == MAX_FRAME) {
                return 0;
            }
            raw[written++] = 0;
        }
    }
    return written;
}

static bool write_frame(const uint8_t *raw, size_t length) {
    uint8_t encoded[MAX_ENCODED + 2] = {0};
    size_t code_at = 1;
    size_t written = 2;
    for (size_t i = 0; i < length; ++i) {
        if (raw[i] == 0) {
            encoded[code_at] = written - code_at;
            code_at = written++;
        } else {
            encoded[written++] = raw[i];
        }
    }
    encoded[code_at] = written - code_at;
    encoded[written++] = 0;
    if (openmbot_link_uart_write(encoded, written)) {
        return true;
    }
    portENTER_CRITICAL(&rx_lock);
    ++health.tx_drops;
    portEXIT_CRITICAL(&rx_lock);
    return false;
}

static bool fresh(mbuild_sensor_t sensor, const core_sample_t *sample, int64_t now) {
    return sample->result == MBUILD_SAMPLE && openmbot_core_sample_current(sensor, sample, now);
}

#if OPENMBOT_SIM_IMU
_Static_assert((int)IMU_PAYLOAD_BYTES <= (int)MAX_PAYLOAD, "IMU snapshot must fit one Link frame");

static void write_imu_vector(uint8_t *output, const float vector[3]) {
    // The configured ±4 g and ±500°/s ranges fit signed 24-bit values at 10 µSI per unit.
    for (size_t axis = 0; axis < 3; ++axis) {
        uint32_t scaled = (uint32_t)lroundf(vector[axis] * 100000.0f);
        for (size_t byte = 0; byte < 3; ++byte) {
            *output++ = scaled >> (8 * byte);
        }
    }
}

static size_t read_imu_state(uint8_t *payload) {
    imu_sample_t sample;
    imu_status_t status = openmbot_imu_snapshot(&sample);
    uint64_t receipt = sample.receipt_us;
    payload[0] = LINK_IMU_NOMINAL_MPU6887;
    payload[1] = status;
    write_le32(payload + 2, receipt);
    write_le32(payload + 6, receipt >> 32);
    write_le32(payload + 10, sample.sequence);
    if (status == IMU_FRESH) {
        write_imu_vector(payload + IMU_HEADER_BYTES, sample.acceleration);
        write_imu_vector(payload + IMU_HEADER_BYTES + 9, sample.gyro);
    } else {
        memset(payload + IMU_HEADER_BYTES, 0, IMU_PAYLOAD_BYTES - IMU_HEADER_BYTES);
    }
    return IMU_PAYLOAD_BYTES;
}
#endif

static size_t read_state(uint8_t *payload, size_t length) {
    int64_t now = esp_timer_get_time();
    if (length == 0) {
        core_sample_t sample;
        openmbot_core_snapshot(MBUILD_BATTERY, 1, &sample);
        bool valid = fresh(MBUILD_BATTERY, &sample, now);
        write_le32(payload, link_ticks(valid ? sample.receipt_us : now));
        payload[4] = valid;
        payload[5] = valid ? sample.wire_value / 10 : 0;
        return 6;
    }
    if (length != 1) {
        return 0;
    }
    #if OPENMBOT_SIM_IMU
    if (payload[0] == LINK_IMU) {
        return read_imu_state(payload);
    }
    #endif
    if (payload[0] == LINK_ENCODERS) {
        core_sample_t wheels[2];
        openmbot_core_snapshot(MBUILD_LEFT_ENCODER, 2, wheels);
        bool left = fresh(MBUILD_LEFT_ENCODER, &wheels[0], now);
        bool right = fresh(MBUILD_RIGHT_ENCODER, &wheels[1], now);
        int64_t receipt = wheels[0].receipt_us > wheels[1].receipt_us
            ? wheels[0].receipt_us : wheels[1].receipt_us;
        write_le32(payload, link_ticks(receipt ? receipt : now));
        payload[4] = left | (right << 1);
        write_le32(payload + 5, left ? wheels[0].wire_value : 0);
        write_le32(payload + 9, right ? wheels[1].wire_value : 0);
        return 13;
    }
    if (payload[0] == LINK_SONAR) {
        core_sample_t sample;
        openmbot_core_snapshot(MBUILD_SONAR, 1, &sample);
        bool valid = fresh(MBUILD_SONAR, &sample, now);
        uint16_t millimeters = valid ? sample.wire_value : 0;
        write_le32(payload, link_ticks(sample.receipt_us ? sample.receipt_us : now));
        payload[4] = valid;
        payload[5] = millimeters;
        payload[6] = millimeters >> 8;
        return 7;
    }
    return 0;
}

#if OPENMBOT_SIM_MOTION
static int16_t signed_le16(const uint8_t *bytes) {
    return (uint16_t)bytes[0] | (uint16_t)bytes[1] << 8;
}

static bool motion_request(uint8_t operation, const uint8_t *payload, size_t length) {
    if (operation == LINK_DRIVE) {
        return length == 6 && openmbot_motion_drive(MOTION_LINK, signed_le16(payload),
            signed_le16(payload + 2), payload[4] | (uint16_t)payload[5] << 8);
    }
    if (length != 0) {
        return false;
    }
    if (operation == LINK_ARM) {
        return openmbot_motion_arm(MOTION_LINK);
    }
    openmbot_motion_disarm(MOTION_REQUESTED_STOP);
    return true;
}
#endif

#if OPENMBOT_SIM_STANDBY
static void standby_witness(link_state_t *link, bool uart_wake) {
    // The test ACK must leave the FIFO before the chip stops its clocks.
    const int64_t drain_deadline = esp_timer_get_time() + 30000;
    uart_dev_t *uart = UART_LL_GET_HW(UART_NUM_0);
    while (!uart_ll_is_tx_idle(uart) && esp_timer_get_time() < drain_deadline) {
        vTaskDelay(1);
    }

    esp_err_t result = uart_ll_is_tx_idle(uart)
        ? esp_sleep_enable_timer_wakeup(WAKE_FALLBACK_US) : ESP_ERR_TIMEOUT;
    if (result == ESP_OK && uart_wake) {
        result = uart_set_wakeup_threshold(UART_NUM_0, 3);
        if (result == ESP_OK) {
            result = esp_sleep_enable_uart_wakeup(UART_NUM_0);
        }
    }

    uint32_t elapsed = 0;
    esp_sleep_wakeup_cause_t cause = ESP_SLEEP_WAKEUP_UNDEFINED;
    if (result == ESP_OK) {
        const int64_t start = esp_timer_get_time();
        result = esp_light_sleep_start();
        elapsed = esp_timer_get_time() - start;
        if (result == ESP_OK) {
            cause = esp_sleep_get_wakeup_cause();
        }
    }
    esp_sleep_disable_wakeup_source(ESP_SLEEP_WAKEUP_TIMER);
    if (uart_wake) {
        esp_sleep_disable_wakeup_source(ESP_SLEEP_WAKEUP_UART);
    }

    const bool disarmed = openmbot_motion_is_disarmed();
    portENTER_CRITICAL(&rx_lock);
    rx_tail = rx_head;
    *link = (link_state_t){ .drops_seen = health.rx_drops };
    health.standby_call_us = elapsed;
    health.standby_result = result;
    health.standby_wake = cause;
    health.standby_disarmed = disarmed;
    portEXIT_CRITICAL(&rx_lock);

    openmbot_motion_set_maintenance(false);
    openmbot_link_uart_write(startup_delimiters, sizeof(startup_delimiters));
}
#endif

static void dispatch(link_state_t *link) {
    #if CONFIG_FREERTOS_GENERATE_RUN_TIME_STATS
    int64_t dispatch_started = esp_timer_get_time();
    #endif
    uint8_t frame[MAX_FRAME];
    size_t frame_length = decode_cobs(link->bytes, link->length, frame);
    if (frame_length < HEADER_BYTES + CRC_BYTES || frame[0] != LINK_VERSION) {
        return;
    }
    size_t end = frame_length - CRC_BYTES;
    if (read_le32(frame + end) != esp_rom_crc32_le(0, frame, end)) {
        return;
    }

    uint8_t operation = frame[1];
    size_t payload_length = end - HEADER_BYTES;
    uint8_t *session = frame + 2;
    uint8_t *payload = frame + HEADER_BYTES;
    uint32_t sequence = read_le32(frame + 10);
    bool maintenance = false;
    #if OPENMBOT_SIM_STANDBY
    int wake_mode = -1;
    #endif

    if (operation == LINK_HELLO) {
        if (payload_length || memcmp(session, no_session, SESSION_BYTES) != 0) {
            return;
        }
        esp_fill_random(link->session, SESSION_BYTES);
        if (memcmp(link->session, no_session, SESSION_BYTES) == 0) {
            return;
        }
        memcpy(session, link->session, SESSION_BYTES);
        link->sequence = 0;
        payload[0] = MICROPY_VERSION_MAJOR;
        payload[1] = MICROPY_VERSION_MINOR;
        payload[2] = MICROPY_VERSION_MICRO;
        payload[3] = LINK_BATTERY | LINK_ENCODERS | LINK_SONAR;
        #if OPENMBOT_SIM_IMU
        payload[3] |= LINK_IMU;
        #endif
        #if OPENMBOT_SIM_MOTION
        openmbot_motion_disarm(MOTION_SESSION_CHANGED);
        payload[3] |= LINK_MOTION;
        #endif
        payload_length = 4;
    } else {
        if (memcmp(session, no_session, SESSION_BYTES) == 0
                || memcmp(session, link->session, SESSION_BYTES) != 0
                || sequence <= link->sequence) {
            return;
        }
        if (operation == LINK_STATUS && payload_length == 0) {
            write_le32(payload, link_ticks(esp_timer_get_time()));
            write_le32(payload + 4, get_gc_free());
            payload_length = 8;
        } else if (operation == LINK_READ_STATE) {
            payload_length = read_state(payload, payload_length);
            if (payload_length == 0) {
                return;
            }
        } else if (operation == LINK_MAINTENANCE && payload_length == 0) {
            maintenance = true;
        #if OPENMBOT_SIM_STANDBY
        } else if (operation == LINK_STANDBY_WITNESS && payload_length == 1
                && (payload[0] == WAKE_TIMER_ONLY || payload[0] == WAKE_UART_WITH_TIMER)) {
            wake_mode = payload[0];
            payload_length = 0;
        #endif
        #if OPENMBOT_SIM_MOTION
        } else if (operation == LINK_ARM || operation == LINK_DRIVE || operation == LINK_STOP) {
            payload[0] = motion_request(operation, payload, payload_length);
            payload_length = 1;
        #endif
        } else if (operation != LINK_PING) {
            return;
        }
        link->sequence = sequence;
    }

    frame[1] |= LINK_REPLY;
    end = HEADER_BYTES + payload_length;
    write_le32(frame + end, esp_rom_crc32_le(0, frame, end));
    #if OPENMBOT_SIM_MOTION
    bool block_motion = maintenance;
    #if OPENMBOT_SIM_STANDBY
    block_motion |= wake_mode >= 0;
    #endif
    if (block_motion) {
        openmbot_motion_set_maintenance(true);
    }
    #endif
    bool sent = write_frame(frame, end + CRC_BYTES);
    #if CONFIG_FREERTOS_GENERATE_RUN_TIME_STATS
    uint32_t elapsed_us = esp_timer_get_time() - dispatch_started;
    portENTER_CRITICAL(&rx_lock);
    ++health.dispatches;
    health.dispatch_us += elapsed_us;
    if (elapsed_us > health.max_dispatch_us) {
        health.max_dispatch_us = elapsed_us;
    }
    portEXIT_CRITICAL(&rx_lock);
    #endif
    #if OPENMBOT_SIM_MOTION
    if (block_motion && !sent) {
        openmbot_motion_set_maintenance(false);
    }
    #endif
    #if OPENMBOT_SIM_STANDBY
    if (sent && wake_mode >= 0) {
        standby_witness(link, wake_mode == WAKE_UART_WITH_TIMER);
    }
    #endif
    if (sent && maintenance) {
        // The upstream ISR and REPL own subsequent bytes until a hard reset.
        // The ACK is already in the FIFO, ahead of any REPL output.
        openmbot_link_maintenance = true;
    }
}

static void transport(void *arg) {
    link_state_t link = {0};
    openmbot_link_uart_write(startup_delimiters, sizeof(startup_delimiters));
    for (;;) {
        for (unsigned budget = 0; budget < RX_BUDGET; ++budget) {
            int byte = read_byte(&link);
            if (byte < 0) {
                break;
            }
            if (byte == 0) {
                if (link.length && !link.discard) {
                    dispatch(&link);
                    if (openmbot_link_maintenance) {
                        vTaskSuspend(NULL);
                    }
                }
                link.length = 0;
                link.discard = false;
            } else if (link.length == MAX_ENCODED) {
                link.discard = true;
            } else if (!link.discard) {
                link.bytes[link.length++] = byte;
            }
        }
        vTaskDelay(1);
    }
}

void openmbot_link_start(void) {
    #if OPENMBOT_SIM_STANDBY
    // Sample before the transport task can dispatch a disarming HELLO.
    const bool disarmed = openmbot_motion_is_disarmed();
    portENTER_CRITICAL(&rx_lock);
    health.startup_disarmed = disarmed;
    portEXIT_CRITICAL(&rx_lock);
    #endif
    if (xTaskCreateStaticPinnedToCore(transport, "core_link", sizeof(transport_stack),
            NULL, 3, transport_stack, &transport_task, TRANSPORT_CORE) == NULL) {
        // A failed native startup leaves the existing maintenance console available.
        #if OPENMBOT_SIM_MOTION
        openmbot_motion_set_maintenance(true);
        #endif
        openmbot_link_maintenance = true;
    }
}
