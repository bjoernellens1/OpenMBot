/* SPDX-License-Identifier: MIT */
// Authenticated PCM speech stream (host text-to-speech to the robot speaker), docs/AUDIO.md.
// Runs inside the Link TCP task on its own authenticated connection, exactly like native_ota.c:
// fixed buffers, no allocation per record. PCM is s16le mono 16 kHz and goes straight to the
// playback ring; the task reads from the socket only while the ring has room.

#include <errno.h>
#include <string.h>

#include "esp_heap_caps.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "lwip/sockets.h"
#include "mbedtls/constant_time.h"
#include "mbedtls/md.h"

#include "audio.h"
#include "audio_stream.h"

enum {
    MAC_BYTES = 32,
    TAG_BYTES = 8,
    DATA_BYTES = 1024,
    MAX_PAYLOAD = 1 + DATA_BYTES,
    HEADER_BYTES = 2,
    DIR_CLIENT = 5,
    DIR_SERVER = 6,
    SEND_DEADLINE_US = 250000,
    IDLE_US = 30000000,
    FLUSH_US = 120000000,
    TAIL_US = 150000,  // DMA tail after the last sample left the ring
    OP_BEGIN = 1,
    OP_PCM = 2,
    OP_END = 3,
    OP_STATUS = 4,
    OP_STOP = 5,
    ST_OK = 0,
    ST_BAD_REQUEST = 1,
    ST_STATE = 2,
    ST_TIMEOUT = 3,
    ST_UNAVAILABLE = 4,
    STREAM_RATE = 16000,
};

typedef struct {
    int fd;
    bool began;
    bool flushing;       // END received: reply once everything has been played
    int64_t drained_us;  // when the ring/notes emptied while flushing, 0 = still playing
    int64_t flush_started_us;
    mbedtls_md_context_t tx_md;
    mbedtls_md_context_t rx_md;
    uint32_t rx_counter;
    uint32_t tx_counter;
    int64_t last_us;
    size_t have;
} stream_t;

static stream_t stream = {.fd = -1};
// Record buffers live on the heap, allocated once at the first connection (not per record), so a
// robot that never streams speech pays no static DRAM.
typedef struct {
    uint8_t rx[HEADER_BYTES + MAX_PAYLOAD + TAG_BYTES];
    uint8_t mac[1 + 4 + HEADER_BYTES + MAX_PAYLOAD];
    uint8_t tx[HEADER_BYTES + 1 + 4 + TAG_BYTES];
} buffers_t;
static buffers_t *bufs;
#define rx_buffer (bufs->rx)
#define mac_input (bufs->mac)
#define tx_buffer (bufs->tx)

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

static void close_session(void) {
    if (stream.fd >= 0) {
        close(stream.fd);
        mbedtls_md_free(&stream.tx_md);
        mbedtls_md_free(&stream.rx_md);
    }
    memset(&stream, 0, sizeof(stream));
    stream.fd = -1;
}

static bool send_all(const uint8_t *bytes, size_t length) {
    int64_t deadline = esp_timer_get_time() + SEND_DEADLINE_US;
    while (length) {
        ssize_t sent = send(stream.fd, bytes, length, 0);
        if (sent > 0) {
            bytes += sent;
            length -= sent;
        } else if ((sent < 0 && errno != EWOULDBLOCK && errno != EAGAIN) || esp_timer_get_time() > deadline) {
            return false;
        } else {
            vTaskDelay(1);
        }
    }
    return true;
}

// Reply payload: status byte, then optional u32 LE (buffered bytes).
static bool reply(uint8_t status, bool with_value, uint32_t value) {
    size_t payload = with_value ? 5 : 1;
    tx_buffer[0] = payload;
    tx_buffer[1] = payload >> 8;
    tx_buffer[2] = status;
    for (unsigned i = 0; with_value && i < 4; ++i) {
        tx_buffer[3 + i] = value >> (8 * i);
    }
    mac_input[0] = DIR_SERVER;
    for (unsigned i = 0; i < 4; ++i) {
        mac_input[1 + i] = stream.tx_counter >> (8 * i);
    }
    memcpy(mac_input + 5, tx_buffer, HEADER_BYTES + payload);
    uint8_t mac[MAC_BYTES];
    if (!record_mac(&stream.tx_md, 5 + HEADER_BYTES + payload, mac)) {
        return false;
    }
    ++stream.tx_counter;
    memcpy(tx_buffer + HEADER_BYTES + payload, mac, TAG_BYTES);
    return send_all(tx_buffer, HEADER_BYTES + payload + TAG_BYTES);
}

// Returns a status; 0xFF means a reply was already sent. Nonzero other statuses close the session.
static uint8_t handle(const uint8_t *payload, size_t length) {
    if (stream.flushing) {
        return ST_STATE;
    }
    switch (payload[0]) {
        case OP_BEGIN: {
            if (length != 3 || stream.began) {
                return stream.began ? ST_STATE : ST_BAD_REQUEST;
            }
            if ((payload[1] | (unsigned)payload[2] << 8) != STREAM_RATE) {
                return ST_BAD_REQUEST;
            }
            if (openmbot_audio_space_bytes() == 0) {
                return ST_UNAVAILABLE;
            }
            stream.began = true;
            return ST_OK;
        }
        case OP_PCM: {
            size_t bytes = length - 1;
            if (!stream.began || bytes == 0 || (bytes & 1)) {
                return stream.began ? ST_BAD_REQUEST : ST_STATE;
            }
            return openmbot_audio_feed(payload + 1, bytes) == bytes ? ST_OK : ST_UNAVAILABLE;
        }
        case OP_END:
            if (!stream.began || length != 1) {
                return ST_STATE;
            }
            openmbot_audio_feed_end();
            stream.flushing = true;
            stream.flush_started_us = esp_timer_get_time();
            stream.drained_us = 0;
            return 0xFF;  // the reply follows when the audio has played out
        case OP_STATUS:
            if (length != 1) {
                return ST_BAD_REQUEST;
            }
            return reply(ST_OK, true, (uint32_t)(openmbot_audio_space_bytes())) ? 0xFF : ST_UNAVAILABLE;
        case OP_STOP:
            openmbot_audio_clear_async();
            return ST_OK;
        default:
            return ST_BAD_REQUEST;
    }
}

// Returns false when the session must close.
static bool process_records(void) {
    for (;;) {
        if (stream.flushing || stream.have < HEADER_BYTES) {
            return true;
        }
        size_t payload = rx_buffer[0] | (size_t)rx_buffer[1] << 8;
        if (payload == 0 || payload > MAX_PAYLOAD) {
            return false;
        }
        size_t total = HEADER_BYTES + payload + TAG_BYTES;
        if (stream.have < total) {
            return true;
        }
        if (rx_buffer[HEADER_BYTES] == OP_PCM && openmbot_audio_space_bytes() < payload - 1) {
            return true;  // ring full: keep the record, retry on the next pass
        }
        if (stream.rx_counter == UINT32_MAX) {
            return false;
        }
        mac_input[0] = DIR_CLIENT;
        for (unsigned i = 0; i < 4; ++i) {
            mac_input[1 + i] = stream.rx_counter >> (8 * i);
        }
        memcpy(mac_input + 5, rx_buffer, HEADER_BYTES + payload);
        uint8_t mac[MAC_BYTES];
        if (!record_mac(&stream.rx_md, 5 + HEADER_BYTES + payload, mac)
                || mbedtls_ct_memcmp(mac, rx_buffer + HEADER_BYTES + payload, TAG_BYTES) != 0) {
            return false;
        }
        ++stream.rx_counter;
        stream.last_us = esp_timer_get_time();
        uint8_t op = rx_buffer[HEADER_BYTES];
        uint8_t status = handle(rx_buffer + HEADER_BYTES, payload);
        if (status == 0xFF) {
            // reply handled (STATUS) or deferred (END)
        } else if (status != ST_OK) {
            reply(status, false, 0);
            return false;
        } else if (op != OP_PCM && !reply(ST_OK, false, 0)) {
            return false;
        }
        memmove(rx_buffer, rx_buffer + total, stream.have - total);
        stream.have -= total;
    }
}

bool openmbot_audio_stream_open(int fd, const uint8_t session_key[32]) {
    close_session();
    if (bufs == NULL) {
        bufs = heap_caps_malloc(sizeof(*bufs), MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    }
    if (bufs == NULL) {
        close(fd);
        return false;
    }
    if (!md_start(&stream.tx_md, session_key)) {
        close(fd);
        memset(&stream, 0, sizeof(stream));
        stream.fd = -1;
        return false;
    }
    if (!md_start(&stream.rx_md, session_key)) {
        mbedtls_md_free(&stream.tx_md);
        close(fd);
        memset(&stream, 0, sizeof(stream));
        stream.fd = -1;
        return false;
    }
    stream.fd = fd;
    stream.last_us = esp_timer_get_time();
    return true;
}

int openmbot_audio_stream_fd(void) {
    if (stream.fd < 0 || stream.flushing) {
        return -1;
    }
    // Room for a full chunk, or a buffered record is already waiting (service retries it).
    return openmbot_audio_space_bytes() >= DATA_BYTES && stream.have < sizeof(rx_buffer) ? stream.fd : -1;
}

void openmbot_audio_stream_service(bool readable) {
    if (stream.fd < 0) {
        return;
    }
    int64_t now = esp_timer_get_time();
    if (stream.flushing) {
        if (openmbot_audio_idle()) {
            if (stream.drained_us == 0) {
                stream.drained_us = now;
            } else if (now - stream.drained_us >= TAIL_US) {
                reply(ST_OK, false, 0);
                stream.flushing = false;
                stream.began = false;
                stream.last_us = now;
                process_records();
            }
        } else {
            stream.drained_us = 0;
        }
        if (stream.flushing && now - stream.flush_started_us > FLUSH_US) {
            reply(ST_TIMEOUT, false, 0);
            close_session();
        }
        return;
    }
    if (now - stream.last_us > IDLE_US) {
        reply(ST_TIMEOUT, false, 0);
        close_session();
        return;
    }
    if (!process_records()) {
        close_session();
        return;
    }
    if (!readable) {
        return;
    }
    ssize_t received = recv(stream.fd, rx_buffer + stream.have, sizeof(rx_buffer) - stream.have, 0);
    if (received > 0) {
        stream.have += received;
        if (!process_records()) {
            close_session();
        }
    } else if (received == 0 || (errno != EWOULDBLOCK && errno != EAGAIN)) {
        close_session();
    }
}
