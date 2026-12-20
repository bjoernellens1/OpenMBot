/* SPDX-License-Identifier: MIT */

#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

extern volatile bool openmbot_link_maintenance;

typedef struct {
    uint32_t rx_high_water;
    uint32_t rx_drops;
    uint32_t tx_drops;
    uint32_t wakeups;
} openmbot_link_health_t;

#define OPENMBOT_LINK_MAX_ENCODED 51

// Replies are COBS-encoded with their trailing 0x00 delimiter.
typedef bool (*openmbot_link_sink_t)(void *context, const uint8_t *encoded, size_t length);

typedef struct {
    uint8_t bytes[OPENMBOT_LINK_MAX_ENCODED];
    size_t length;
    bool discard;
    uint32_t drops_seen;
    uint8_t session[8];
    uint32_t sequence;
    openmbot_link_sink_t sink;
    void *sink_context;
    uint8_t motion_owner;  // motion_owner_t
    bool remote;           // refuses MAINTENANCE
    bool armed;            // an ARM from this session succeeded and no STOP/HELLO followed
} openmbot_link_session_t;

#if OPENMBOT_LINK_TCP
typedef struct {
    uint32_t connections;
    uint32_t auth_failures;
    uint32_t link_lost;
} openmbot_link_tcp_health_t;

void openmbot_link_session_init_tcp(openmbot_link_session_t *session,
                                    openmbot_link_sink_t sink, void *context);
// Dispatches one COBS frame without its delimiter; returns false if it was malformed.
bool openmbot_link_session_frame(openmbot_link_session_t *session,
                                 const uint8_t *encoded, size_t length);
bool openmbot_link_begin_ota(void);
void openmbot_link_end_ota(void);
// `ota_port` 0 disables the authenticated OTA listener (docs/OTA-WIFI.md).
void openmbot_link_tcp_start(uint16_t port, uint16_t ota_port, const uint8_t key[32]);
openmbot_link_tcp_health_t openmbot_link_tcp_health(void);
// Unlocked single-byte reads by the TCP task's owner; display use only.
uint32_t openmbot_link_tcp_stack_free(void);
bool openmbot_link_tcp_session_open(void);
bool openmbot_link_tcp_session_armed(void);
#endif

void openmbot_link_start(void);
void openmbot_link_set_gc_free(size_t bytes);
// Called from the UART0 ISR in maintenance; the idle auto-exit counts from the last RX byte.
void openmbot_link_note_rx(size_t length);
// Called when the REPL writes to UART0 in maintenance; renews the idle auto-exit like an RX byte.
void openmbot_link_note_tx(size_t length);
// True once MicroPython can take over UART0; MAINTENANCE answers a 1-byte 0 payload until then.
extern volatile bool openmbot_link_repl_ready;
// Milliseconds since the last UART0 RX byte; UINT32_MAX if none yet.
uint32_t openmbot_link_rx_age_ms(void);
// Seconds until maintenance auto-exits (restart); 0 when not counting.
uint32_t openmbot_link_maintenance_remaining_s(void);
void openmbot_link_receive_isr(const uint8_t *bytes, size_t length);
openmbot_link_health_t openmbot_link_health(void);
// Milliseconds since the USB transport last received a valid frame; UINT32_MAX if never.
uint32_t openmbot_link_usb_frame_age_ms(void);

// The ESP32 port provides a nonblocking, all-or-none write into the UART FIFO.
bool openmbot_link_uart_write(const uint8_t *bytes, size_t length);
