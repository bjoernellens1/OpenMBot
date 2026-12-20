/* SPDX-License-Identifier: MIT */
#pragma once

#include <stdbool.h>
#include <stdint.h>

/* DualShock 4 teleoperation over Bluetooth Classic (Bluepad32 on BTstack, docs/GAMEPAD.md). */
enum { GAMEPAD_CUE_NONE, GAMEPAD_CUE_HORN, GAMEPAD_CUE_HELLO, GAMEPAD_CUE_SONAR };
typedef struct {
    bool connected;
    uint8_t mode;       /* gp_mode_t: 0 disconnected, 1 disarmed, 2 armed */
    uint8_t speed_percent;
    uint8_t steering_sticks;
    uint8_t cue;
    uint32_t lightbar_rgb;
    uint8_t dpad;
    uint8_t misc;
    uint16_t buttons;
    int32_t lx, ly, rx, ry, l2, r2;
    uint32_t age_ms;    /* since the latest report */
} openmbot_gamepad_t;

/* Radio duty of the Bluetooth host: pairing window (inquiry + page scan), bonded-but-absent
 * (page scan only, ~1 %), or off (controller connected, or nothing bonded). */
enum { GAMEPAD_SCAN_OFF = 0, GAMEPAD_SCAN_PAGE = 1, GAMEPAD_SCAN_PAIRING = 2 };

typedef struct {
    bool connected;
    bool mode;          /* gamepad mode: Bluetooth powered only while on (default off, persisted) */
    bool powered;       /* HCI working */
    float rate_hz;
    uint32_t drops;     /* silent gaps above the staleness limit while connected */
    uint8_t scan_state; /* GAMEPAD_SCAN_* */
    uint32_t pairing_left_s;
    uint32_t radio_changes; /* scan state transitions since boot */
    bool sniff;             /* the controller's ACL link is in sniff mode */
    bool coex_wifi;         /* coexistence prefers Wi-Fi (else balance) */
    uint32_t idle_s;        /* seconds since last stick/button activity while connected (0 when absent) */
    bool auto_wake;         /* periodic BT auto-wake polling enabled (persisted in NVS) */
    bool poll_listening;    /* currently inside a short periodic page-scan burst */
    uint32_t poll_cycles;   /* total periodic wake bursts since boot */
} openmbot_gamepad_health_t;

/* True while Bluetooth is powered (gamepad mode on and HCI working): the radio is shared with Wi-Fi. */
bool openmbot_gamepad_radio_busy(void);
/* Bluetooth memory was returned to the heap at boot (gamepad mode off): mode on takes effect after a reboot. */
bool openmbot_gamepad_bt_released(void);
bool openmbot_gamepad_reboot_needed(void);

/* Starts the BTstack/Bluepad32 task. Idempotent. */
void openmbot_gamepad_start(void);
/* Pairing window: scan for a controller in pairing mode and replace the stored one. */
void openmbot_gamepad_pair(bool on);
/* Gamepad mode: on powers the Bluetooth HCI/controller, off powers it down so Wi-Fi has the whole
 * radio. Persisted in NVS ("openmbot"/"gpmode"); turns itself off after GAMEPAD_IDLE_OFF_MS without
 * a connected controller. gamepad_pair(true) turns it on. */
void openmbot_gamepad_mode_set(bool on);
bool openmbot_gamepad_mode_get(void);
/* Periodic BT auto-wake polling: briefly wakes HCI for GP_POLL_WINDOW_MS every GP_POLL_INTERVAL_MS
 * when BT mode is off and Wi-Fi teleop/OTA/SoftAP/motion are idle, so pressing PS auto-connects.
 * Persisted in NVS ("openmbot"/"gpawake"), default off (keeps ~60 KiB BTDM DRAM released). */
void openmbot_gamepad_auto_wake_set(bool on);
bool openmbot_gamepad_auto_wake_get(void);
/* On-board A/B input sampled by the board I2C task. */
void openmbot_gamepad_panel(bool valid, uint8_t buttons, uint32_t now_ms);
/* Latest state; false until a controller has connected. */
bool openmbot_gamepad_read(openmbot_gamepad_t *out);
openmbot_gamepad_health_t openmbot_gamepad_health(void);
/* Seconds left in the pairing window, 0 when closed (auto-closes after 60 s). */
uint32_t openmbot_gamepad_pairing_left_s(void);
