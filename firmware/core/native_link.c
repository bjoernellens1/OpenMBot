/* SPDX-License-Identifier: MIT */

#include <string.h>

#include "esp_attr.h"
#include "esp_random.h"
#include "esp_rom_crc.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/idf_additions.h"
#include "freertos/task.h"
#ifndef traceISR_EXIT_TO_SCHEDULER  // IDF 5.5 portYIELD_FROM_ISR uses it; FreeRTOS.h hides the default here
#define traceISR_EXIT_TO_SCHEDULER()
#endif
#include "py/mpconfig.h"
#include "py/obj.h"
#include "py/smallint.h"

#include "core_state.h"
#include "native_link.h"
#include "motion.h"
#include "uart0_pm.h"
#include "uart0_pm_logic.h"

enum {
    LINK_VERSION = 1,
    LINK_HELLO = 1,
    LINK_PING = 2,
    LINK_STATUS = 3,
    LINK_MAINTENANCE = 4,
    LINK_READ_STATE = 5,
    LINK_REBOOT = 9,  // TCP only; accepted while disarmed (docs/LINK-TCP.md)
    LINK_CLOCK = 10,  // empty request; reply = u64 rx_us, u64 tx_us (device esp_timer, docs/TIMING.md)
    LINK_CAP_STAMPED = 0x10,  // HELLO capability: CLOCK op and stamped READ_STATE selectors
    LINK_STAMPED = 0x80,      // READ_STATE selector flag: legacy reply + u64 acquisition stamps
    #if OPENMBOT_SIM_MOTION || OPENMBOT_MOTION
    LINK_ARM = 6,
    LINK_DRIVE = 7,
    LINK_STOP = 8,
    LINK_MOTION = 8,
    #endif
    LINK_REPLY = 0x80,
    LINK_BATTERY = 1,
    LINK_ENCODERS = 2,
    LINK_SONAR = 4,
    LINK_FLAGS = 8,  // READ_STATE selector: flags byte + remaining maintenance auto-exit seconds
    FLAG_MAINTENANCE = 1,
    FLAG_ARMED = 2,
    FLAG_DRIVING = 4,
    MAINT_IDLE_S = 60,    // leave maintenance after this long without a UART0 RX byte
    REBOOT_DELAY_MS = 200,
    SESSION_BYTES = 8,
    HEADER_BYTES = 14,
    CRC_BYTES = 4,
    MAX_PAYLOAD = 32,
    MAX_FRAME = HEADER_BYTES + MAX_PAYLOAD + CRC_BYTES,
    MAX_ENCODED = MAX_FRAME + 1,
    TRANSPORT_CORE = 0,
    RX_CAPACITY = 256,
    RX_BUDGET = 128,
    NOTIFY_TIMEOUT_MS = 20,  // fallback wake when no RX notification arrives
    STACK_BYTES = 3072,
};

_Static_assert(MAX_FRAME < 254, "Link COBS frames require at most one code per zero");
_Static_assert(RX_CAPACITY == UINT8_MAX + 1, "Link ring indices wrap at its size");

DRAM_ATTR volatile bool openmbot_link_maintenance;

static const uint8_t no_session[SESSION_BYTES];
static DRAM_ATTR portMUX_TYPE rx_lock = portMUX_INITIALIZER_UNLOCKED;
static DRAM_ATTR uint8_t ring[RX_CAPACITY];
static DRAM_ATTR uint8_t rx_head;
static DRAM_ATTR uint8_t rx_tail;
static DRAM_ATTR openmbot_link_health_t health;
static uint32_t vm_gc_free;

static StaticTask_t transport_task;
static DRAM_ATTR volatile TaskHandle_t transport_handle;
static StackType_t transport_stack[STACK_BYTES / sizeof(StackType_t)];

_Static_assert(OPENMBOT_LINK_MAX_ENCODED == MAX_ENCODED, "Link session buffer matches the frame bound");
_Static_assert(sizeof(((openmbot_link_session_t *)0)->session) == SESSION_BYTES, "session id size");

typedef openmbot_link_session_t link_state_t;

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
    // Wake the transport task instead of letting it poll every tick.
    TaskHandle_t handle = transport_handle;
    if (length > 0 && handle != NULL) {
        BaseType_t woken = pdFALSE;
        vTaskNotifyGiveFromISR(handle, &woken);
        if (woken) {
            portYIELD_FROM_ISR(woken);
        }
    }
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

static void write_le64(uint8_t *bytes, uint64_t value) {
    for (size_t i = 0; i < 8; ++i) {
        bytes[i] = value >> (8 * i);
    }
}

static uint32_t link_ticks(int64_t us) {
    return (us / 1000) & (MICROPY_PY_TIME_TICKS_PERIOD - 1);
}

// Last UART0 RX time (low 32 bits of esp_timer microseconds; wraps harmlessly for spans < 71 min).
static DRAM_ATTR volatile uint32_t last_rx_us;
static DRAM_ATTR volatile uint32_t last_tx_us;  // last REPL output in maintenance (the snippet is alive)
static volatile bool maint_timer_running;
// Set by the MicroPython task once the VM can take over UART0 (before boot.py/main.py). MAINTENANCE is
// refused with a not-ready reply until then; a running main.py is interrupted by the host with Ctrl-C.
DRAM_ATTR volatile bool openmbot_link_repl_ready;

void openmbot_link_note_tx(size_t length) {
    if (length) {
        last_tx_us = (uint32_t)esp_timer_get_time();
    }
}

void IRAM_ATTR openmbot_link_note_rx(size_t length) {
    if (length) {
        last_rx_us = (uint32_t)esp_timer_get_time();
    }
}

uint32_t openmbot_link_rx_age_ms(void) {
    uint32_t then = last_rx_us;
    return then == 0 ? UINT32_MAX : ((uint32_t)esp_timer_get_time() - then) / 1000u;
}

uint32_t openmbot_link_maintenance_remaining_s(void) {
    if (!openmbot_link_maintenance || !maint_timer_running) {
        return 0;
    }
    return uart0_pm_maint_remaining_s((uint32_t)esp_timer_get_time(), last_rx_us, last_tx_us, MAINT_IDLE_S);
}

// Leave maintenance the simple safe way: motion is disarmed first, then the chip restarts
// (the confirmed A/B slot boots again).
static void restart_disarmed(void) {
    #if OPENMBOT_SIM_MOTION || OPENMBOT_MOTION
    openmbot_motion_disarm(MOTION_MAINTENANCE);
    #endif
    esp_restart();
}

static void restart_timer_cb(void *arg) {
    restart_disarmed();
}

static void maintenance_idle_cb(void *arg) {
    // Inactivity timeout: any UART0 RX byte or REPL output renews it.
    if (uart0_pm_maint_remaining_s((uint32_t)esp_timer_get_time(), last_rx_us, last_tx_us, MAINT_IDLE_S) == 0) {
        restart_disarmed();
    }
}

static void start_maintenance_idle_timer(void) {
    static esp_timer_handle_t timer;
    last_rx_us = last_tx_us = (uint32_t)esp_timer_get_time();
    const esp_timer_create_args_t args = {.callback = maintenance_idle_cb, .name = "maint_idle"};
    if (timer == NULL && esp_timer_create(&args, &timer) != ESP_OK) {
        return;
    }
    if (esp_timer_start_periodic(timer, 1000000) == ESP_OK) {
        maint_timer_running = true;
    }
}

static void schedule_restart(void) {
    static esp_timer_handle_t timer;
    const esp_timer_create_args_t args = {.callback = restart_timer_cb, .name = "link_reboot"};
    if (timer == NULL && esp_timer_create(&args, &timer) != ESP_OK) {
        return;
    }
    esp_timer_start_once(timer, REBOOT_DELAY_MS * 1000);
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

// The only UART0 TX path of the Link: light sleep must not stop the UART clock while the FIFO drains.
static bool link_uart_write(const uint8_t *bytes, size_t length) {
    openmbot_uart0_pm_tx();
    bool ok = openmbot_link_uart_write(bytes, length);
    openmbot_uart0_pm_tx();  // the drain window counts from the end of the write
    return ok;
}

#if OPENMBOT_LINK_TCP
static bool ota_reserved, usb_maintenance_reserved;

bool openmbot_link_begin_ota(void) {
    portENTER_CRITICAL(&rx_lock);
    const bool available = !ota_reserved && !usb_maintenance_reserved && !openmbot_link_maintenance;
    if (available) {
        ota_reserved = true;
    }
    portEXIT_CRITICAL(&rx_lock);
    return available;
}

void openmbot_link_end_ota(void) {
    portENTER_CRITICAL(&rx_lock);
    ota_reserved = false;
    portEXIT_CRITICAL(&rx_lock);
}

static bool reserve_usb_maintenance(void) {
    portENTER_CRITICAL(&rx_lock);
    const bool available = !ota_reserved;
    if (available) {
        usb_maintenance_reserved = true;
    }
    portEXIT_CRITICAL(&rx_lock);
    return available;
}
#endif

static bool uart_sink(void *context, const uint8_t *encoded, size_t length) {
    return link_uart_write(encoded, length);
}

static bool write_frame(link_state_t *link, const uint8_t *raw, size_t length) {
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
    if (link->sink(link->sink_context, encoded, written)) {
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

// READ_STATE. Selector byte with LINK_STAMPED set returns the legacy reply followed by the
// acquisition stamps (u64 LE, device esp_timer microseconds; 0 = no sample): battery +8,
// encoders +16 (left, right), sonar +8. Legacy requests and replies are unchanged.
static size_t read_state(uint8_t *payload, size_t length) {
    int64_t now = esp_timer_get_time();
    const bool stamped = length == 1 && (payload[0] & LINK_STAMPED);
    const uint8_t selector = stamped ? payload[0] & ~LINK_STAMPED : length == 1 ? payload[0] : 0;
    if (length == 0 || (stamped && selector == LINK_BATTERY)) {
        core_sample_t sample;
        openmbot_core_snapshot(MBUILD_BATTERY, 1, &sample);
        bool valid = fresh(MBUILD_BATTERY, &sample, now);
        write_le32(payload, link_ticks(valid ? sample.receipt_us : now));
        payload[4] = valid;
        // Link keeps its percent byte: linear 3.3 V = 0 % to 4.2 V = 100 %, clamped.
        int32_t percent = (sample.wire_value - 3300 + 4) / 9;
        payload[5] = valid ? (sample.wire_value <= 3300 ? 0 : percent > 100 ? 100 : percent) : 0;
        if (stamped) {
            write_le64(payload + 6, valid ? (uint64_t)sample.stamp_us : 0);
            return 14;
        }
        return 6;
    }
    if (length != 1) {
        return 0;
    }
    if (selector == LINK_ENCODERS) {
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
        if (stamped) {
            write_le64(payload + 13, left ? (uint64_t)wheels[0].stamp_us : 0);
            write_le64(payload + 21, right ? (uint64_t)wheels[1].stamp_us : 0);
            return 29;
        }
        return 13;
    }
    if (payload[0] == LINK_FLAGS) {
        uint32_t remaining = openmbot_link_maintenance_remaining_s();
        uint8_t flags = openmbot_link_maintenance ? FLAG_MAINTENANCE : 0;
        #if OPENMBOT_SIM_MOTION || OPENMBOT_MOTION
        openmbot_motion_status_t motion = openmbot_motion_status();
        flags |= (motion.maintenance ? FLAG_MAINTENANCE : 0) | (motion.owner ? FLAG_ARMED : 0)
            | (motion.driving ? FLAG_DRIVING : 0);
        #endif
        payload[0] = flags;
        payload[1] = remaining;
        payload[2] = remaining >> 8;
        #if OPENMBOT_SIM_MOTION || OPENMBOT_MOTION
        // Diagnostics (older clients read only the first 3 bytes): latest stop reason and
        // per-reason disarm counts since boot, saturated at 255.
        payload[3] = (uint8_t)motion.stop;
        uint32_t counts[16];
        openmbot_motion_stop_counts(counts);
        for (int i = 0; i < 16; ++i) {
            payload[4 + i] = counts[i] > 255 ? 255 : (uint8_t)counts[i];
        }
        return 20;
        #else
        return 3;
        #endif
    }
    if (selector == LINK_SONAR) {
        core_sample_t sample;
        openmbot_core_snapshot(MBUILD_SONAR, 1, &sample);
        bool valid = fresh(MBUILD_SONAR, &sample, now);
        uint16_t millimeters = valid ? sample.wire_value : 0;
        write_le32(payload, link_ticks(sample.receipt_us ? sample.receipt_us : now));
        payload[4] = valid;
        payload[5] = millimeters;
        payload[6] = millimeters >> 8;
        if (stamped) {
            write_le64(payload + 7, valid ? (uint64_t)sample.stamp_us : 0);
            return 15;
        }
        return 7;
    }
    return 0;
}

#if OPENMBOT_SIM_MOTION || OPENMBOT_MOTION
static int16_t signed_le16(const uint8_t *bytes) {
    return (uint16_t)bytes[0] | (uint16_t)bytes[1] << 8;
}

static bool motion_request(link_state_t *link, uint8_t operation, const uint8_t *payload, size_t length) {
    motion_owner_t owner = link->motion_owner;
    if (operation == LINK_DRIVE) {
        return length == 6 && openmbot_motion_drive(owner, signed_le16(payload),
            signed_le16(payload + 2), payload[4] | (uint16_t)payload[5] << 8);
    }
    if (length != 0) {
        return false;
    }
    if (operation == LINK_ARM) {
        link->armed = openmbot_motion_arm(owner);
        return link->armed;
    }
    link->armed = false;
    openmbot_motion_disarm(MOTION_REQUESTED_STOP);
    return true;
}
#endif

static DRAM_ATTR volatile uint32_t usb_frame_ms;
static DRAM_ATTR volatile bool usb_frame_seen;

uint32_t openmbot_link_usb_frame_age_ms(void) {
    return usb_frame_seen ? (uint32_t)(esp_timer_get_time() / 1000) - usb_frame_ms : UINT32_MAX;
}

static void dispatch(link_state_t *link) {
    const int64_t rx_us = esp_timer_get_time();
    uint8_t frame[MAX_FRAME];
    size_t frame_length = decode_cobs(link->bytes, link->length, frame);
    if (frame_length < HEADER_BYTES + CRC_BYTES || frame[0] != LINK_VERSION) {
        return;
    }
    size_t end = frame_length - CRC_BYTES;
    if (read_le32(frame + end) != esp_rom_crc32_le(0, frame, end)) {
        return;
    }
    if (!link->remote) {
        usb_frame_ms = esp_timer_get_time() / 1000;
        usb_frame_seen = true;
    }

    uint8_t operation = frame[1];
    size_t payload_length = end - HEADER_BYTES;
    uint8_t *session = frame + 2;
    uint8_t *payload = frame + HEADER_BYTES;
    uint32_t sequence = read_le32(frame + 10);
    bool maintenance = false;
    bool reboot = false;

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
        payload[3] = LINK_BATTERY | LINK_ENCODERS | LINK_SONAR | LINK_CAP_STAMPED;
        #if OPENMBOT_SIM_MOTION || OPENMBOT_MOTION
        // A (re)connect releases only what this session itself armed. Disarming whoever holds motion here
        // let a new Link client take the lease from a streaming MAVLink controller (ONE motor authority).
        if (link->armed) {
            openmbot_motion_disarm_owner(link->motion_owner, MOTION_SESSION_CHANGED);
        }
        link->armed = false;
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
        } else if (operation == LINK_CLOCK && payload_length == 0) {
            write_le64(payload, (uint64_t)rx_us);
            write_le64(payload + 8, (uint64_t)esp_timer_get_time());  // tx stamp, just before framing
            payload_length = 16;
        } else if (operation == LINK_MAINTENANCE && payload_length == 0 && !link->remote) {
            #if OPENMBOT_LINK_TCP
            maintenance = openmbot_link_repl_ready && reserve_usb_maintenance();
            #else
            maintenance = openmbot_link_repl_ready;
            #endif
            if (!maintenance) {
                payload[0] = 0;  // VM still starting or Wi-Fi OTA has reserved flash
                payload_length = 1;
            }
        } else if (operation == LINK_REBOOT && payload_length == 0 && link->remote) {
            bool disarmed = true;
            #if OPENMBOT_SIM_MOTION || OPENMBOT_MOTION
            openmbot_motion_status_t motion = openmbot_motion_status();
            disarmed = motion.owner == 0 && !motion.driving;
            #endif
            payload[0] = disarmed;
            payload_length = 1;
            reboot = disarmed;
        #if OPENMBOT_SIM_MOTION || OPENMBOT_MOTION
        } else if (operation == LINK_ARM || operation == LINK_DRIVE || operation == LINK_STOP) {
            payload[0] = motion_request(link, operation, payload, payload_length);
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
    #if OPENMBOT_SIM_MOTION || OPENMBOT_MOTION
    if (maintenance) {
        openmbot_motion_set_maintenance(true);
    }
    #endif
    bool sent = write_frame(link, frame, end + CRC_BYTES);
    #if OPENMBOT_SIM_MOTION || OPENMBOT_MOTION
    if (maintenance && !sent) {
        openmbot_motion_set_maintenance(false);
    }
    #endif
    #if OPENMBOT_LINK_TCP
    if (maintenance && !sent) {
        portENTER_CRITICAL(&rx_lock);
        usb_maintenance_reserved = false;
        portEXIT_CRITICAL(&rx_lock);
    }
    #endif
    if (sent && maintenance) {
        // The upstream ISR and REPL own subsequent bytes until a hard reset.
        // The ACK is already in the FIFO, ahead of any REPL output.
        start_maintenance_idle_timer();
        openmbot_link_maintenance = true;
        openmbot_uart0_pm_service();  // hold the no-light-sleep lock for the whole REPL session
    }
    if (sent && reboot) {
        schedule_restart();
    }
}

#if OPENMBOT_LINK_TCP
void openmbot_link_session_init_tcp(link_state_t *session, openmbot_link_sink_t sink, void *context) {
    memset(session, 0, sizeof(*session));
    session->sink = sink;
    session->sink_context = context;
    session->motion_owner = MOTION_LINK_TCP;
    session->remote = true;
}

bool openmbot_link_session_frame(link_state_t *session, const uint8_t *encoded, size_t length) {
    if (length == 0 || length > MAX_ENCODED || memchr(encoded, 0, length) != NULL) {
        return false;
    }
    memcpy(session->bytes, encoded, length);
    session->length = length;
    dispatch(session);
    session->length = 0;
    return true;
}
#endif

static void transport(void *arg) {
    link_state_t link = {.sink = uart_sink, .motion_owner = MOTION_LINK};
    static const uint8_t startup[4];
    link_uart_write(startup, sizeof(startup));
    for (;;) {
        bool drained = false;
        for (unsigned budget = 0; budget < RX_BUDGET; ++budget) {
            int byte = read_byte(&link);
            if (byte < 0) {
                drained = true;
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
        openmbot_uart0_pm_service();
        if (!drained) {
            vTaskDelay(1);  // budget exhausted with bytes pending: yield one tick, as before
        } else if (ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(NOTIFY_TIMEOUT_MS)) != 0) {
            portENTER_CRITICAL(&rx_lock);
            ++health.wakeups;
            portEXIT_CRITICAL(&rx_lock);
        }
    }
}

void openmbot_link_start(void) {
    openmbot_uart0_pm_init();
    transport_handle = xTaskCreateStaticPinnedToCore(transport, "core_link", sizeof(transport_stack),
        NULL, 3, transport_stack, &transport_task, TRANSPORT_CORE);
    if (transport_handle == NULL) {
        // A failed native startup leaves the existing maintenance console available.
        #if OPENMBOT_SIM_MOTION || OPENMBOT_MOTION
        openmbot_motion_set_maintenance(true);
        #endif
        openmbot_link_maintenance = true;
        openmbot_uart0_pm_service();
    }
}
