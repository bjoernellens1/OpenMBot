// OpenMBot Core power policy: pure decision logic (no ESP-IDF calls), host-testable.
// The power manager (power.c) gathers inputs every 100 ms, calls power_policy_step()
// and applies the returned level. Design: docs/POWER.md.
#include "power_policy.h"

void power_config_default(power_config_t *config) {
    config->idle_after_ms = 30000;         // 30 s
    config->standby_after_ms = 120000;     // 2 min
    config->deep_after_ms = 600000;        // 10 min
    config->deep_no_wifi_after_ms = 300000; // 5 min
    config->checkin_interval_s = 60;
    config->low_battery_checkin_s = 600;
    config->low_battery_percent = 15;
    config->critical_deep_after_ms = 30000;
    config->charge_deep_after_ms = 300000;
}

void power_state_init(power_state_t *state, uint32_t now_ms) {
    state->level = POWER_ACTIVE;
    state->last_activity_ms = now_ms;
    state->wifi_lost_since_ms = 0;
}

static bool power_hard_hold(const power_inputs_t *inputs) {
    return inputs->armed || inputs->driving || inputs->teleop_client || inputs->gamepad_mode ||
           inputs->maintenance || inputs->ota_in_progress || inputs->usb_link_active ||
           inputs->host_keep_awake;
}

power_decision_t power_policy_step(power_state_t *state, const power_config_t *config,
                                   const power_inputs_t *inputs) {
    const bool hold = power_hard_hold(inputs);
    const bool activity = inputs->motion_detected || inputs->mavlink_peer;
    const uint32_t now = inputs->now_ms;
    power_level_t level;
    power_decision_t decision;

    // 1./2. Hard holds and activity refresh the activity timestamp.
    if (hold || activity) {
        state->last_activity_ms = now;
    }

    // 3. Track Wi-Fi connectivity (unsigned subtraction stays wrap-safe).
    if (inputs->wifi_connected) {
        state->wifi_lost_since_ms = 0;
    } else if (state->wifi_lost_since_ms == 0) {
        state->wifi_lost_since_ms = now;
    }

    if (hold) {
        // 1. Any hard hold keeps the robot awake.
        level = POWER_ACTIVE;
    } else {
        // 4. Otherwise pick the level by idle time (wrap-safe).
        const uint32_t idle_ms = now - state->last_activity_ms;
        // Charging with the chassis off: nothing can move, so deep sleep sooner (the charger works without the MCU).
        uint32_t deep_after = config->deep_after_ms;
        if (inputs->chassis_off_usb && config->charge_deep_after_ms != 0 && config->charge_deep_after_ms < deep_after) {
            deep_after = config->charge_deep_after_ms;
        }
        if (idle_ms < config->idle_after_ms) {
            level = POWER_ACTIVE;
        } else if (idle_ms < config->standby_after_ms) {
            level = POWER_IDLE;
        } else if (config->deep_after_ms == 0 || idle_ms < deep_after) {
            level = POWER_STANDBY;
        } else {
            level = POWER_DEEP;
        }
        // A robot that lost its network must not sit awake forever.
        if (config->deep_after_ms != 0 && state->wifi_lost_since_ms != 0 &&
            now - state->wifi_lost_since_ms >= config->deep_no_wifi_after_ms) {
            level = POWER_DEEP;
        }
        // 2. Activity brings STANDBY/IDLE back to IDLE; it never forces ACTIVE.
        if (activity && level == POWER_ACTIVE) {
            level = POWER_IDLE;
        }
    }

    // A critical battery overrides every hold except an OTA write: warn first (STATUSTEXT, screen, LEDs), then sleep.
    if (inputs->battery_critical_ms != 0 && config->critical_deep_after_ms != 0 &&
        inputs->battery_critical_ms >= config->critical_deep_after_ms && !inputs->ota_in_progress) {
        level = POWER_DEEP;
    }

    // 5. Deep-sleep check-in period (faster when the battery is low).
    decision.deep_sleep_s = config->checkin_interval_s;
    if (inputs->battery_percent != 255 && inputs->battery_percent < config->low_battery_percent) {
        decision.deep_sleep_s = config->low_battery_checkin_s;
    }

    // 6. Report and store the new level.
    decision.changed = level != state->level;
    decision.level = level;
    state->level = level;
    return decision;
}

const char *power_level_name(power_level_t level) {
    switch (level) {
    case POWER_ACTIVE: return "active";
    case POWER_IDLE: return "idle";
    case POWER_STANDBY: return "standby";
    case POWER_DEEP: return "deep";
    default: return "?";
    }
}
