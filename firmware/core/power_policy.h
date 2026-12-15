// OpenMBot Core power policy: pure decision logic (no ESP-IDF calls), host-testable.
// The power manager (power.c) gathers inputs every 100 ms, calls power_policy_step()
// and applies the returned level. Design: docs/POWER.md.
#pragma once

#include <stdbool.h>
#include <stdint.h>

typedef enum {
    POWER_ACTIVE = 0,   // full speed, no automatic sleep (armed, teleop, gamepad, OTA, maintenance, USB)
    POWER_IDLE = 1,     // dynamic frequency scaling + automatic light sleep, Wi-Fi associated
    POWER_STANDBY = 2,  // like IDLE with sensors slowed (encoders 5 Hz, sonar on-change), display dimmed
    POWER_DEEP = 3,     // deep sleep; RTC timer (and RTC GPIO if available) wakes for a check-in
} power_level_t;

typedef struct {
    // Hard holds: any true keeps POWER_ACTIVE.
    bool armed;              // a motion owner holds the lease
    bool driving;
    bool teleop_client;      // Link TCP session open (web/terminal teleop, dashboard)
    bool gamepad_mode;       // Bluetooth gamepad mode on
    bool maintenance;        // USB maintenance REPL
    bool ota_in_progress;
    bool usb_link_active;    // USB Link frames within the last 3 s
    bool host_keep_awake;    // host asked to stay awake (check-in reply or command), until it expires
    // Soft inputs.
    bool wifi_connected;
    bool mavlink_peer;       // a ground station is talking to us
    bool motion_detected;    // IMU wake-on-motion event within the last 2 s
    uint8_t battery_percent; // 0..100, 255 = unknown
    uint32_t now_ms;         // monotonic ms since boot
    // Power-state model (power_state.h).
    uint32_t battery_critical_ms;  // battery critical (and no external supply) for this long; 0 = not critical
    bool chassis_off_usb;          // chassis switch off, USB powers the CyberPi (charging): nothing can be driven
} power_inputs_t;

typedef struct {
    uint32_t idle_after_ms;          // ACTIVE -> IDLE after this long without holds/activity (default 30 s)
    uint32_t standby_after_ms;       // IDLE -> STANDBY (default 2 min)
    uint32_t deep_after_ms;          // STANDBY -> DEEP (default 10 min); 0 disables deep sleep
    uint32_t deep_no_wifi_after_ms;  // no Wi-Fi at all for this long -> DEEP (default 5 min)
    uint32_t checkin_interval_s;     // deep-sleep wake period for a host check-in (default 60 s)
    uint32_t low_battery_checkin_s;  // check-in period when battery < low_battery_percent (default 600 s)
    uint8_t low_battery_percent;     // default 15
    uint32_t critical_deep_after_ms; // battery critical this long -> DEEP even with holds (default 30 s, 0 disables)
    uint32_t charge_deep_after_ms;   // chassis off on USB: STANDBY -> DEEP after this idle time (default 5 min, 0 = deep_after_ms)
} power_config_t;

typedef struct {
    power_level_t level;
    uint32_t last_activity_ms;       // last time a hold or activity input was seen
    uint32_t wifi_lost_since_ms;     // 0 while connected
} power_state_t;

typedef struct {
    power_level_t level;             // level to apply now
    uint32_t deep_sleep_s;           // when level == POWER_DEEP: RTC timer wake period
    bool changed;                    // level differs from the previous step
} power_decision_t;

void power_config_default(power_config_t *config);
void power_state_init(power_state_t *state, uint32_t now_ms);
power_decision_t power_policy_step(power_state_t *state, const power_config_t *config,
                                   const power_inputs_t *inputs);
const char *power_level_name(power_level_t level);
