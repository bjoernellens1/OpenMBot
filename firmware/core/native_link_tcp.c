/* SPDX-License-Identifier: MIT */
// OpenMBot Link over TCP, see docs/LINK-TCP.md. One task multiplexes the listener, one
// pending handshake and the single authenticated connection so that an unauthenticated
// peer can neither stall nor starve the active session.

#include <errno.h>
#include <fcntl.h>
#include <string.h>

#include "esp_attr.h"
#include "esp_random.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/idf_additions.h"
#include "freertos/task.h"
#include "lwip/inet.h"
#include "lwip/sockets.h"
#include "mbedtls/constant_time.h"
#include "mbedtls/md.h"

#include "motion.h"
#include "native_link.h"
#include "native_ota.h"
#if OPENMBOT_AUDIO
#include "audio_stream.h"
#endif

enum {
    TCP_CORE = 1,
    TCP_PRIORITY = 4,
    STACK_BYTES = 8192,
    KEY_BYTES = 32,
    NONCE_BYTES = 16,
    MAC_BYTES = 32,
    TAG_BYTES = 8,
    MAX_RECORD = 250,
    HANDSHAKE_US = 2000000,
    SILENCE_US = 250000,
    POLL_MS = 10,
    SEND_DEADLINE_US = 25000,
    DIR_CLIENT = 1,
    DIR_SERVER = 2,
};

static const char magic[] = "OMBT1";
static const char label_client[] = "OpenMBot Link TCP v1 client";
static const char label_server[] = "OpenMBot Link TCP v1 server";
static const char label_session[] = "OpenMBot Link TCP v1 session";

typedef struct {
    int fd;
    bool ota;  // accepted on the OTA port: authenticated sessions go to native_ota.c
    bool audio;  // accepted on the speech-stream port: sessions go to audio_stream.c
    int64_t deadline_us;
    uint8_t server_nonce[NONCE_BYTES];
    uint8_t buffer[NONCE_BYTES + MAC_BYTES];
    size_t have;
} pending_t;

typedef struct {
    int fd;
    uint8_t session_key[MAC_BYTES];
    mbedtls_md_context_t tx_md;
    mbedtls_md_context_t rx_md;
    bool broken;  // a failed send desynchronises the stream: close after the frame returns
    uint32_t rx_counter;
    uint32_t tx_counter;
    int64_t last_record_us;
    uint8_t buffer[1 + MAX_RECORD + TAG_BYTES];
    size_t have;
    openmbot_link_session_t link;
} active_t;

static StaticTask_t tcp_task;
static TaskHandle_t tcp_handle;
static StackType_t tcp_stack[STACK_BYTES / sizeof(StackType_t)];
static bool started;
static uint16_t listen_port;
static uint16_t ota_port;
#if OPENMBOT_AUDIO
static uint16_t audio_port;
#endif
static uint8_t link_key[KEY_BYTES];
static pending_t pending = {.fd = -1};
static active_t active = {.fd = -1};
static uint8_t mac_input[1 + 4 + 1 + MAX_RECORD];
static DRAM_ATTR portMUX_TYPE health_lock = portMUX_INITIALIZER_UNLOCKED;
static openmbot_link_tcp_health_t health;

openmbot_link_tcp_health_t openmbot_link_tcp_health(void) {
    portENTER_CRITICAL(&health_lock);
    openmbot_link_tcp_health_t snapshot = health;
    portEXIT_CRITICAL(&health_lock);
    return snapshot;
}

static void count(uint32_t *field) {
    portENTER_CRITICAL(&health_lock);
    ++*field;
    portEXIT_CRITICAL(&health_lock);
}

// One-shot HMAC: handshake only (a few per connection). Per-record MACs use persistent contexts.
static bool hmac(const uint8_t *key, const uint8_t *data, size_t length, uint8_t out[MAC_BYTES]) {
    return mbedtls_md_hmac(mbedtls_md_info_from_type(MBEDTLS_MD_SHA256), key, KEY_BYTES,
        data, length, out) == 0;
}

// HMAC(K, label || first || second) with 16-byte nonces.
static bool handshake_mac(const uint8_t *key, const char *label, size_t label_length,
        const uint8_t *first, const uint8_t *second, uint8_t out[MAC_BYTES]) {
    uint8_t input[sizeof(label_session) + 2 * NONCE_BYTES];
    memcpy(input, label, label_length);
    memcpy(input + label_length, first, NONCE_BYTES);
    memcpy(input + label_length + NONCE_BYTES, second, NONCE_BYTES);
    return hmac(key, input, label_length + 2 * NONCE_BYTES, out);
}

static bool send_all(int fd, const uint8_t *bytes, size_t length) {
    // Sockets are nonblocking: a peer that does not drain its window is dropped.
    int64_t deadline = esp_timer_get_time() + SEND_DEADLINE_US;
    while (length) {
        ssize_t sent = send(fd, bytes, length, 0);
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

// Per-record MAC on a persistent context: no allocation on the hot path.
static bool record_mac(mbedtls_md_context_t *md, const uint8_t *data, size_t length,
        uint8_t out[MAC_BYTES]) {
    return mbedtls_md_hmac_reset(md) == 0 && mbedtls_md_hmac_update(md, data, length) == 0
        && mbedtls_md_hmac_finish(md, out) == 0;
}

static bool session_md_start(mbedtls_md_context_t *md, const uint8_t *key) {
    mbedtls_md_init(md);
    if (mbedtls_md_setup(md, mbedtls_md_info_from_type(MBEDTLS_MD_SHA256), 1) != 0
            || mbedtls_md_hmac_starts(md, key, MAC_BYTES) != 0) {
        mbedtls_md_free(md);
        return false;
    }
    return true;
}

static void set_options(int fd) {
    int one = 1;
    int idle = 2, interval = 1, probes = 3;
    setsockopt(fd, IPPROTO_TCP, TCP_NODELAY, &one, sizeof(one));
    setsockopt(fd, SOL_SOCKET, SO_KEEPALIVE, &one, sizeof(one));
    setsockopt(fd, IPPROTO_TCP, TCP_KEEPIDLE, &idle, sizeof(idle));
    setsockopt(fd, IPPROTO_TCP, TCP_KEEPINTVL, &interval, sizeof(interval));
    setsockopt(fd, IPPROTO_TCP, TCP_KEEPCNT, &probes, sizeof(probes));
    fcntl(fd, F_SETFL, fcntl(fd, F_GETFL, 0) | O_NONBLOCK);
}

static void close_pending(void) {
    if (pending.fd >= 0) {
        close(pending.fd);
        pending.fd = -1;
    }
    memset(&pending, 0, sizeof(pending));
    pending.fd = -1;
}

bool openmbot_link_tcp_session_open(void) {
    return *(volatile int *)&active.fd >= 0;
}

bool openmbot_link_tcp_session_armed(void) {
    return *(volatile bool *)&active.link.armed;
}

static void close_active(void) {
    if (active.fd >= 0) {
        close(active.fd);
        // Socket close, failure and eviction disarm immediately; HELLO-level state dies with it.
        openmbot_motion_disarm_owner(MOTION_LINK_TCP, MOTION_LINK_LOST);
        mbedtls_md_free(&active.tx_md);
        mbedtls_md_free(&active.rx_md);
    }
    memset(&active, 0, sizeof(active));
    active.fd = -1;
}

static void tcp_disarm_silence(void) {
    active.link.armed = false;
    // Motion may already have disarmed (or lost ownership): only a held lease counts as lost.
    if (openmbot_motion_disarm_owner(MOTION_LINK_TCP, MOTION_LINK_LOST)) {
        count(&health.link_lost);
    }
}

static bool tcp_sink(void *context, const uint8_t *encoded, size_t length) {
    active_t *connection = context;
    // Drop the 0x00 delimiter; one record carries exactly one frame.
    size_t payload = length - 1;
    uint8_t record[1 + OPENMBOT_LINK_MAX_ENCODED + TAG_BYTES];
    record[0] = payload;
    memcpy(record + 1, encoded, payload);
    mac_input[0] = DIR_SERVER;
    for (unsigned i = 0; i < 4; ++i) {
        mac_input[1 + i] = connection->tx_counter >> (8 * i);
    }
    mac_input[5] = payload;
    memcpy(mac_input + 6, encoded, payload);
    uint8_t mac[MAC_BYTES];
    if (connection->tx_counter == UINT32_MAX || !record_mac(&connection->tx_md, mac_input, 6 + payload, mac)) {
        connection->broken = true;
        return false;
    }
    ++connection->tx_counter;
    memcpy(record + 1 + payload, mac, TAG_BYTES);
    if (!send_all(connection->fd, record, 1 + payload + TAG_BYTES)) {
        // The counter already advanced: the peer can no longer follow the stream.
        connection->broken = true;
        return false;
    }
    return true;
}

static void start_pending(int fd, bool for_ota, bool for_audio) {
    set_options(fd);
    pending.fd = fd;
    pending.ota = for_ota;
    pending.audio = for_audio;
    pending.deadline_us = esp_timer_get_time() + HANDSHAKE_US;
    esp_fill_random(pending.server_nonce, NONCE_BYTES);
    uint8_t hello[sizeof(magic) - 1 + NONCE_BYTES];
    memcpy(hello, magic, sizeof(magic) - 1);
    memcpy(hello + sizeof(magic) - 1, pending.server_nonce, NONCE_BYTES);
    if (!send_all(fd, hello, sizeof(hello))) {
        close_pending();
    }
}

static void authenticate_pending(void) {
    const uint8_t *client_nonce = pending.buffer;
    uint8_t expected[MAC_BYTES];
    bool ok = handshake_mac(link_key, label_client, sizeof(label_client) - 1,
        pending.server_nonce, client_nonce, expected)
        && mbedtls_ct_memcmp(expected, pending.buffer + NONCE_BYTES, MAC_BYTES) == 0;
    if (!ok) {
        count(&health.auth_failures);
        close_pending();
        return;
    }
    uint8_t reply[MAC_BYTES];
    uint8_t session_key[MAC_BYTES];
    if (!handshake_mac(link_key, label_server, sizeof(label_server) - 1,
            client_nonce, pending.server_nonce, reply)
            || !handshake_mac(link_key, label_session, sizeof(label_session) - 1,
            pending.server_nonce, client_nonce, session_key)
            || !send_all(pending.fd, reply, sizeof(reply))) {
        close_pending();
        return;
    }
#if OPENMBOT_AUDIO
    if (pending.audio) {
        // The speech stream never touches the Link session or motion.
        int fd = pending.fd;
        memset(&pending, 0, sizeof(pending));
        pending.fd = -1;
        openmbot_audio_stream_open(fd, session_key);
        count(&health.connections);
        return;
    }
#endif
    if (pending.ota) {
        // OTA sessions leave the Link session alone; native_ota.c blocks motion itself.
        int fd = pending.fd;
        memset(&pending, 0, sizeof(pending));
        pending.fd = -1;
        openmbot_ota_open(fd, session_key);
        count(&health.connections);
        return;
    }
    // A newly authenticated connection evicts the previous one and disarms motion.
    close_active();
    if (!session_md_start(&active.tx_md, session_key)) {
        close_pending();
        return;
    }
    if (!session_md_start(&active.rx_md, session_key)) {
        mbedtls_md_free(&active.tx_md);
        close_pending();
        return;
    }
    active.fd = pending.fd;
    pending.fd = -1;
    memcpy(active.session_key, session_key, sizeof(session_key));
    active.last_record_us = esp_timer_get_time();
    openmbot_link_session_init_tcp(&active.link, tcp_sink, &active);
    count(&health.connections);
    memset(&pending, 0, sizeof(pending));
    pending.fd = -1;
}

static void service_pending(const fd_set *readable) {
    if (esp_timer_get_time() > pending.deadline_us) {
        count(&health.auth_failures);
        close_pending();
    } else if (FD_ISSET(pending.fd, readable)) {
        ssize_t received = recv(pending.fd, pending.buffer + pending.have,
            sizeof(pending.buffer) - pending.have, 0);
        if (received > 0) {
            pending.have += received;
            if (pending.have == sizeof(pending.buffer)) {
                authenticate_pending();
            }
        } else if (received == 0 || (errno != EWOULDBLOCK && errno != EAGAIN)) {
            close_pending();
        }
    }
}

// Returns false when the connection must close.
static bool process_records(void) {
    for (;;) {
        if (active.have == 0) {
            return true;
        }
        size_t payload = active.buffer[0];
        if (payload == 0 || payload > MAX_RECORD) {
            return false;
        }
        size_t total = 1 + payload + TAG_BYTES;
        if (active.have < total) {
            return true;
        }
        if (active.rx_counter == UINT32_MAX) {
            return false;
        }
        mac_input[0] = DIR_CLIENT;
        for (unsigned i = 0; i < 4; ++i) {
            mac_input[1 + i] = active.rx_counter >> (8 * i);
        }
        memcpy(mac_input + 5, active.buffer, 1 + payload);
        uint8_t mac[MAC_BYTES];
        if (!record_mac(&active.rx_md, mac_input, 6 + payload, mac)
                || mbedtls_ct_memcmp(mac, active.buffer + 1 + payload, TAG_BYTES) != 0) {
            return false;
        }
        ++active.rx_counter;
        active.last_record_us = esp_timer_get_time();
        // A malformed frame is ignored exactly like a bad frame on USB.
        openmbot_link_session_frame(&active.link, active.buffer + 1, payload);
        if (active.broken) {
            return false;
        }
        memmove(active.buffer, active.buffer + total, active.have - total);
        active.have -= total;
    }
}

static void service_active(const fd_set *readable) {
    if (FD_ISSET(active.fd, readable)) {
        ssize_t received = recv(active.fd, active.buffer + active.have,
            sizeof(active.buffer) - active.have, 0);
        if (received > 0) {
            active.have += received;
            if (!process_records()) {
                close_active();
                return;
            }
        } else if (received == 0 || (errno != EWOULDBLOCK && errno != EAGAIN)) {
            close_active();
            return;
        }
    }
    if (active.link.armed && esp_timer_get_time() - active.last_record_us > SILENCE_US) {
        tcp_disarm_silence();
    }
}

static int open_listener(uint16_t port) {
    int fd = socket(AF_INET, SOCK_STREAM, IPPROTO_IP);
    if (fd < 0) {
        return -1;
    }
    int one = 1;
    setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, &one, sizeof(one));
    struct sockaddr_in address = {
        .sin_family = AF_INET,
        .sin_port = htons(port),
        .sin_addr.s_addr = htonl(INADDR_ANY),
    };
    if (bind(fd, (struct sockaddr *)&address, sizeof(address)) != 0 || listen(fd, 1) != 0) {
        close(fd);
        return -1;
    }
    fcntl(fd, F_SETFL, fcntl(fd, F_GETFL, 0) | O_NONBLOCK);
    return fd;
}

static void accept_one(int listener, bool for_ota, bool for_audio) {
    int fd = accept(listener, NULL, NULL);
    if (fd >= 0) {
        if (pending.fd >= 0) {
            close(fd);  // one handshake at a time keeps the active session unstarved
        } else {
            start_pending(fd, for_ota, for_audio);
        }
    }
}

static void serve(void *arg) {
    int listener = -1;
    int ota_listener = -1;
#if OPENMBOT_AUDIO
    int audio_listener = -1;
#endif
    for (;;) {
        if (listener < 0) {
            // Wi-Fi may not be up yet: retry until the stack accepts the bind.
            listener = open_listener(listen_port);
            if (listener < 0) {
                vTaskDelay(pdMS_TO_TICKS(500));
                continue;
            }
        }
        if (ota_port != 0 && ota_listener < 0) {
            ota_listener = open_listener(ota_port);
        }
#if OPENMBOT_AUDIO
        if (audio_port != 0 && audio_listener < 0) {
            audio_listener = open_listener(audio_port);
        }
#endif
        fd_set readable;
        FD_ZERO(&readable);
        FD_SET(listener, &readable);
        int highest = listener;
#if OPENMBOT_AUDIO
        int audio_fd = openmbot_audio_stream_fd();
        int watched[] = {ota_listener, pending.fd, active.fd, openmbot_ota_fd(), audio_listener, audio_fd};
#else
        int watched[] = {ota_listener, pending.fd, active.fd, openmbot_ota_fd()};
#endif
        for (unsigned i = 0; i < sizeof(watched) / sizeof(watched[0]); ++i) {
            if (watched[i] >= 0) {
                FD_SET(watched[i], &readable);
                highest = watched[i] > highest ? watched[i] : highest;
            }
        }
        struct timeval timeout = {.tv_sec = 0, .tv_usec = POLL_MS * 1000};
        if (select(highest + 1, &readable, NULL, NULL, &timeout) < 0) {
            vTaskDelay(1);
            continue;
        }
        if (FD_ISSET(listener, &readable)) {
            accept_one(listener, false, false);
        }
        if (ota_listener >= 0 && FD_ISSET(ota_listener, &readable)) {
            accept_one(ota_listener, true, false);
        }
#if OPENMBOT_AUDIO
        if (audio_listener >= 0 && FD_ISSET(audio_listener, &readable)) {
            accept_one(audio_listener, false, true);
        }
#endif
        if (pending.fd >= 0) {
            service_pending(&readable);
        }
        if (active.fd >= 0) {
            service_active(&readable);
        }
        int ota_fd = openmbot_ota_fd();
        openmbot_ota_service(ota_fd >= 0 && FD_ISSET(ota_fd, &readable));
#if OPENMBOT_AUDIO
        openmbot_audio_stream_service(audio_fd >= 0 && FD_ISSET(audio_fd, &readable));
#endif
    }
}

#if OPENMBOT_AUDIO
void openmbot_audio_stream_set_port(uint16_t port) {
    audio_port = port;  // before openmbot_link_tcp_start; 0 leaves the speech stream off
}
#endif

void openmbot_link_tcp_start(uint16_t port, uint16_t ota, const uint8_t key[KEY_BYTES]) {
    if (started) {
        return;
    }
    listen_port = port;
    ota_port = ota;
    memcpy(link_key, key, KEY_BYTES);
    tcp_handle = xTaskCreateStaticPinnedToCore(serve, "link_tcp", sizeof(tcp_stack), NULL,
        TCP_PRIORITY, tcp_stack, &tcp_task, TCP_CORE);
    if (tcp_handle != NULL) {
        started = true;
    }
}

uint32_t openmbot_link_tcp_stack_free(void) {
    return tcp_handle != NULL ? uxTaskGetStackHighWaterMark(tcp_handle) : 0;
}
