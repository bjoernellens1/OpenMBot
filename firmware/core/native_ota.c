/* SPDX-License-Identifier: MIT */
// Authenticated Wi-Fi OTA, see docs/OTA-WIFI.md. Runs inside the Link TCP task on its own
// authenticated connection: the stream goes straight into the inactive OTA partition, with a
// fixed record buffer and no per-chunk allocation. Motion is blocked for the whole update.

#include <errno.h>
#include <string.h>

#include "esp_ota_ops.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "lwip/sockets.h"
#include "mbedtls/constant_time.h"
#include "mbedtls/md.h"
#include "mbedtls/sha256.h"

#include "motion.h"
#if OPENMBOT_CONTACT
#include "contact_capture.h"
#include "contact_feed.h"
#include "drivers/imu.h"
#endif
#include "native_ota.h"
#include "native_link.h"

enum {
    MAC_BYTES = 32,
    TAG_BYTES = 8,
    DATA_BYTES = 1024,
    MAX_PAYLOAD = 1 + DATA_BYTES,
    HEADER_BYTES = 2,
    BEGIN_BYTES = 1 + 4 + 32,
    DIR_CLIENT = 3,
    DIR_SERVER = 4,
    SEND_DEADLINE_US = 250000,
    IDLE_US = 30000000,
    STREAM_IDLE_US = 10000000,
    REBOOT_DELAY_US = 1500000,
    YIELD_EVERY = 32,
    OP_BEGIN = 1,
    OP_DATA = 2,
    OP_END = 3,
    OP_CONFIRM = 0x10,
    OP_STATE = 0x11,
    #if OPENMBOT_CONTACT
    OP_CAP_INFO = 0x20,   // docs/CONTACT.md "Capture": raw IMU capture export, refused while a motion lease is active
    OP_CAP_READ = 0x21,
    OP_CAP_MARK = 0x22,
    CAP_REPLY_EXTRA = CAP_READ_HEADER + CAP_READ_MAX * CAP_REC_BYTES,
    CAP_READ_MIN_US = 2000,
    #endif
    ST_OK = 0,
    ST_BAD_REQUEST = 1,
    ST_ARMED = 2,
    ST_SIZE = 3,
    ST_FLASH = 4,
    ST_HASH = 5,
    ST_STATE = 6,
    ST_TIMEOUT = 7,
};

typedef enum { PHASE_IDLE, PHASE_STREAM } phase_t;

typedef struct {
    int fd;
    phase_t phase;
    mbedtls_md_context_t tx_md;
    mbedtls_md_context_t rx_md;
    uint32_t rx_counter;
    uint32_t tx_counter;
    int64_t last_us;
    size_t have;
    esp_ota_handle_t handle;
    const esp_partition_t *target;
    mbedtls_sha256_context sha;
    uint8_t expected_sha[32];
    uint32_t size;
    uint32_t received;
    uint32_t chunks;
    bool blocked;  // this session holds the motion block
} ota_t;

static ota_t ota = {.fd = -1};
static int64_t reboot_at_us;
static uint8_t rx_buffer[HEADER_BYTES + MAX_PAYLOAD + TAG_BYTES];
static uint8_t mac_input[1 + 4 + HEADER_BYTES + MAX_PAYLOAD];
#if OPENMBOT_CONTACT
static uint8_t tx_buffer[HEADER_BYTES + 1 + CAP_REPLY_EXTRA + TAG_BYTES];
#else
static uint8_t tx_buffer[HEADER_BYTES + 1 + OPENMBOT_OTA_LABEL_MAX + 1 + TAG_BYTES];
#endif

static bool md_start(mbedtls_md_context_t *md, const uint8_t *key) {
    mbedtls_md_init(md);
    if (mbedtls_md_setup(md, mbedtls_md_info_from_type(MBEDTLS_MD_SHA256), 1) != 0
            || mbedtls_md_hmac_starts(md, key, MAC_BYTES) != 0) {
        mbedtls_md_free(md);
        return false;
    }
    return true;
}

static bool record_mac(mbedtls_md_context_t *md, size_t length, uint8_t out[MAC_BYTES]) {
    return mbedtls_md_hmac_reset(md) == 0 && mbedtls_md_hmac_update(md, mac_input, length) == 0
        && mbedtls_md_hmac_finish(md, out) == 0;
}

static void abort_update(void) {
    if (ota.phase == PHASE_STREAM) {
        esp_ota_abort(ota.handle);
        mbedtls_sha256_free(&ota.sha);
    }
    ota.phase = PHASE_IDLE;
}

static void release_block(void) {
    // After a successful END the block stays until the new image boots.
    if (ota.blocked && reboot_at_us == 0) {
        #if OPENMBOT_SIM_MOTION || OPENMBOT_MOTION
        openmbot_motion_set_maintenance(false);
        #endif
        openmbot_link_end_ota();
        ota.blocked = false;
    }
}

static void close_session(void) {
    if (ota.fd >= 0) {
        close(ota.fd);
        abort_update();
        release_block();
        mbedtls_md_free(&ota.tx_md);
        mbedtls_md_free(&ota.rx_md);
    }
    memset(&ota, 0, sizeof(ota));
    ota.fd = -1;
}

static bool send_all(const uint8_t *bytes, size_t length) {
    int64_t deadline = esp_timer_get_time() + SEND_DEADLINE_US;
    while (length) {
        ssize_t sent = send(ota.fd, bytes, length, 0);
        if (sent > 0) {
            bytes += sent;
            length -= sent;
        } else if ((sent < 0 && errno != EWOULDBLOCK && errno != EAGAIN)
                || esp_timer_get_time() > deadline) {
            return false;
        } else {
            vTaskDelay(1);
        }
    }
    return true;
}

// Reply payload: status byte, then `extra`.
static bool reply(uint8_t status, const uint8_t *extra, size_t extra_length) {
    size_t payload = 1 + extra_length;
    tx_buffer[0] = payload;
    tx_buffer[1] = payload >> 8;
    tx_buffer[2] = status;
    if (extra_length) {
        memcpy(tx_buffer + 3, extra, extra_length);
    }
    mac_input[0] = DIR_SERVER;
    for (unsigned i = 0; i < 4; ++i) {
        mac_input[1 + i] = ota.tx_counter >> (8 * i);
    }
    memcpy(mac_input + 5, tx_buffer, HEADER_BYTES + payload);
    uint8_t mac[MAC_BYTES];
    if (!record_mac(&ota.tx_md, 5 + HEADER_BYTES + payload, mac)) {
        return false;
    }
    ++ota.tx_counter;
    memcpy(tx_buffer + HEADER_BYTES + payload, mac, TAG_BYTES);
    return send_all(tx_buffer, HEADER_BYTES + payload + TAG_BYTES);
}

void openmbot_ota_state(char label[OPENMBOT_OTA_LABEL_MAX + 1], bool *pending_verify) {
    const esp_partition_t *running = esp_ota_get_running_partition();
    esp_ota_img_states_t state;
    memset(label, 0, OPENMBOT_OTA_LABEL_MAX + 1);
    if (running != NULL) {
        strncpy(label, running->label, OPENMBOT_OTA_LABEL_MAX);
    }
    *pending_verify = running != NULL && esp_ota_get_state_partition(running, &state) == ESP_OK
        && state == ESP_OTA_IMG_PENDING_VERIFY;
}

static uint8_t begin_update(const uint8_t *payload, size_t length) {
    if (length != BEGIN_BYTES) {
        return ST_BAD_REQUEST;
    }
    uint32_t size = payload[1] | (uint32_t)payload[2] << 8 | (uint32_t)payload[3] << 16
        | (uint32_t)payload[4] << 24;
    const esp_partition_t *target = esp_ota_get_next_update_partition(NULL);
    if (target == NULL || size == 0 || size > target->size) {
        return ST_SIZE;
    }
    if (!openmbot_link_begin_ota()) {
        return ST_ARMED;   // Another OTA or USB maintenance has reserved flash.
    }
    #if OPENMBOT_SIM_MOTION || OPENMBOT_MOTION
    if (!openmbot_motion_try_maintenance()) {
        openmbot_link_end_ota();
        return ST_ARMED;
    }
    #endif
    ota.blocked = true;
    // Sequential writes: erase lazily instead of the whole slot up front.
    if (esp_ota_begin(target, OTA_WITH_SEQUENTIAL_WRITES, &ota.handle) != ESP_OK) {
        return ST_FLASH;
    }
    mbedtls_sha256_init(&ota.sha);
    mbedtls_sha256_starts(&ota.sha, 0);
    memcpy(ota.expected_sha, payload + 5, sizeof(ota.expected_sha));
    ota.target = target;
    ota.size = size;
    ota.received = 0;
    ota.chunks = 0;
    ota.phase = PHASE_STREAM;
    return ST_OK;
}

static uint8_t finish_update(void) {
    if (ota.received != ota.size) {
        return ST_SIZE;
    }
    uint8_t digest[32];
    mbedtls_sha256_finish(&ota.sha, digest);
    if (mbedtls_ct_memcmp(digest, ota.expected_sha, sizeof(digest)) != 0) {
        return ST_HASH;
    }
    esp_err_t end = esp_ota_end(ota.handle);
    mbedtls_sha256_free(&ota.sha);
    ota.phase = PHASE_IDLE;  // the handle is consumed either way
    if (end != ESP_OK || esp_ota_set_boot_partition(ota.target) != ESP_OK) {
        return ST_FLASH;
    }
    return ST_OK;
}

#if OPENMBOT_CONTACT
// Capture export (docs/CONTACT.md): read only, never while a lease is active, at most one chunk per CAP_READ_MIN_US so it cannot starve the
// control and pose tasks. Mark is O(1) (an atomic flag the IMU task consumes) and allowed at any time.
static uint8_t handle_capture(const uint8_t *payload, size_t length) {
    static int64_t last_read_us;
    if (payload[0] == OP_CAP_MARK) {
        if (length != 1) {
            return ST_BAD_REQUEST;  // validated before the flag is touched
        }
        contact_capture_request_mark();
        return ST_OK;
    }
    const openmbot_motion_status_t motion = openmbot_motion_status();
    if (!contact_capture_export_allowed(motion.owner != 0, motion.driving)) {
        return ST_ARMED;
    }
    static uint8_t extra[(int)CAP_REPLY_EXTRA > (int)CAP_INFO_BYTES ? (int)CAP_REPLY_EXTRA : (int)CAP_INFO_BYTES];  // the Link task is the only user: not on its stack
    if (payload[0] == OP_CAP_INFO) {
        if (length != 1) {
            return ST_BAD_REQUEST;
        }
        uint8_t sha[16] = {0};
        const esp_app_desc_t *desc = esp_ota_get_app_description();
        if (desc != NULL) {
            memcpy(sha, desc->app_elf_sha256, sizeof(sha));
        }
        cap_timing_t timing;
        contact_feed_timing(&timing);
        cap_source_t source;
        contact_feed_source(&source);
        cap_imu_info_t imu;
        const bool have_imu = openmbot_imu_diag_read(&imu);  // false before the IMU task published: zeros, mode 0
        const uint32_t n = contact_capture_info(extra, esp_timer_get_time(), sha, &timing, &source, have_imu ? &imu : NULL);
        return reply(ST_OK, extra, n) ? 0xFF : ST_FLASH;
    }
    if (length != 11 || payload[6] == 0) {  // op, buffer, index u32, count, slot identity u32
        return ST_BAD_REQUEST;
    }
    const int64_t now = esp_timer_get_time();
    if (now - last_read_us < CAP_READ_MIN_US) {
        vTaskDelay(1);
    }
    last_read_us = esp_timer_get_time();
    const uint32_t index = payload[2] | (uint32_t)payload[3] << 8 | (uint32_t)payload[4] << 16 | (uint32_t)payload[5] << 24;
    const uint32_t expect = payload[7] | (uint32_t)payload[8] << 8 | (uint32_t)payload[9] << 16 | (uint32_t)payload[10] << 24;
    uint8_t flags;
    uint32_t seq;
    const uint32_t n = contact_capture_read(payload[1], index, payload[6], expect, extra + CAP_READ_HEADER, &flags, &seq);
    extra[0] = flags;
    extra[1] = (uint8_t)n;
    for (unsigned i = 0; i < 4; ++i) {  // little endian
        extra[2 + i] = (uint8_t)(index >> (8 * i));
        extra[6 + i] = (uint8_t)(seq >> (8 * i));
    }
    return reply(ST_OK, extra, CAP_READ_HEADER + (size_t)n * CAP_REC_BYTES) ? 0xFF : ST_FLASH;
}
#endif

// Returns a status; nonzero closes the session (after an error reply).
static uint8_t handle(const uint8_t *payload, size_t length, bool *reboot) {
    switch (payload[0]) {
        case OP_BEGIN:
            return ota.phase == PHASE_IDLE ? begin_update(payload, length) : ST_STATE;
        case OP_DATA:
            if (ota.phase != PHASE_STREAM || length < 2 || ota.received + (length - 1) > ota.size) {
                return ota.phase != PHASE_STREAM ? ST_STATE : ST_SIZE;
            }
            if (esp_ota_write(ota.handle, payload + 1, length - 1) != ESP_OK) {
                return ST_FLASH;
            }
            mbedtls_sha256_update(&ota.sha, payload + 1, length - 1);
            ota.received += length - 1;
            if (++ota.chunks % YIELD_EVERY == 0) {
                vTaskDelay(1);  // keep the idle task fed during a long stream
            }
            return ST_OK;
        case OP_END: {
            if (ota.phase != PHASE_STREAM || length != 1) {
                return ST_STATE;
            }
            uint8_t status = finish_update();
            *reboot = status == ST_OK;
            return status;
        }
        case OP_CONFIRM:
            if (ota.phase != PHASE_IDLE || length != 1) {
                return ST_STATE;
            }
            return esp_ota_mark_app_valid_cancel_rollback() == ESP_OK ? ST_OK : ST_FLASH;
        case OP_STATE: {
            if (ota.phase != PHASE_IDLE || length != 1) {
                return ST_STATE;
            }
            char label[OPENMBOT_OTA_LABEL_MAX + 1];
            bool pending;
            openmbot_ota_state(label, &pending);
            uint8_t extra[1 + OPENMBOT_OTA_LABEL_MAX];
            size_t n = strlen(label);
            extra[0] = pending;
            memcpy(extra + 1, label, n);
            return reply(ST_OK, extra, 1 + n) ? 0xFF : ST_FLASH;  // 0xFF: reply already sent
        }
        #if OPENMBOT_CONTACT
        case OP_CAP_INFO:
        case OP_CAP_READ:
        case OP_CAP_MARK:
            return ota.phase == PHASE_IDLE ? handle_capture(payload, length) : ST_STATE;
        #endif
        default:
            return ST_BAD_REQUEST;
    }
}

// Returns false when the session must close.
static bool process_records(void) {
    for (;;) {
        if (ota.have < HEADER_BYTES) {
            return true;
        }
        size_t payload = rx_buffer[0] | (size_t)rx_buffer[1] << 8;
        if (payload == 0 || payload > MAX_PAYLOAD) {
            return false;
        }
        size_t total = HEADER_BYTES + payload + TAG_BYTES;
        if (ota.have < total) {
            return true;
        }
        if (ota.rx_counter == UINT32_MAX) {
            return false;
        }
        mac_input[0] = DIR_CLIENT;
        for (unsigned i = 0; i < 4; ++i) {
            mac_input[1 + i] = ota.rx_counter >> (8 * i);
        }
        memcpy(mac_input + 5, rx_buffer, HEADER_BYTES + payload);
        uint8_t mac[MAC_BYTES];
        if (!record_mac(&ota.rx_md, 5 + HEADER_BYTES + payload, mac)
                || mbedtls_ct_memcmp(mac, rx_buffer + HEADER_BYTES + payload, TAG_BYTES) != 0) {
            return false;
        }
        ++ota.rx_counter;
        ota.last_us = esp_timer_get_time();
        bool reboot = false;
        uint8_t status = handle(rx_buffer + HEADER_BYTES, payload, &reboot);
        if (status == 0xFF) {
            status = ST_OK;
        } else if (status != ST_OK) {
            reply(status, NULL, 0);
            return false;
        } else if (rx_buffer[HEADER_BYTES] != OP_DATA && !reply(ST_OK, NULL, 0)) {
            return false;
        }
        if (reboot) {
            reboot_at_us = esp_timer_get_time() + REBOOT_DELAY_US;
            // Keep motion blocked until the new image boots.
        }
        memmove(rx_buffer, rx_buffer + total, ota.have - total);
        ota.have -= total;
    }
}

bool openmbot_ota_open(int fd, const uint8_t session_key[32]) {
    close_session();
    if (!md_start(&ota.tx_md, session_key)) {
        close(fd);
        memset(&ota, 0, sizeof(ota));
        ota.fd = -1;
        return false;
    }
    if (!md_start(&ota.rx_md, session_key)) {
        mbedtls_md_free(&ota.tx_md);
        close(fd);
        memset(&ota, 0, sizeof(ota));
        ota.fd = -1;
        return false;
    }
    ota.fd = fd;
    ota.phase = PHASE_IDLE;
    ota.last_us = esp_timer_get_time();
    return true;
}

int openmbot_ota_fd(void) {
    return ota.fd;
}

void openmbot_ota_service(bool readable) {
    int64_t now = esp_timer_get_time();
    if (reboot_at_us != 0 && now > reboot_at_us) {
        esp_restart();
    }
    if (ota.fd < 0) {
        return;
    }
    if (reboot_at_us == 0
            && now - ota.last_us > (ota.phase == PHASE_STREAM ? STREAM_IDLE_US : IDLE_US)) {
        reply(ST_TIMEOUT, NULL, 0);
        close_session();
        return;
    }
    if (!readable) {
        return;
    }
    ssize_t received = recv(ota.fd, rx_buffer + ota.have, sizeof(rx_buffer) - ota.have, 0);
    if (received > 0) {
        ota.have += received;
        if (!process_records()) {
            close_session();
        }
    } else if (received == 0 || (errno != EWOULDBLOCK && errno != EAGAIN)) {
        close_session();
    }
}
