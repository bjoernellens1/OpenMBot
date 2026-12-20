/* SPDX-License-Identifier: MIT */

#include <string.h>

#include "drivers.h"

#if __has_include("freertos/FreeRTOS.h")
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
static portMUX_TYPE lock = portMUX_INITIALIZER_UNLOCKED;
void drivers_lock(void) { portENTER_CRITICAL(&lock); }
void drivers_unlock(void) { portEXIT_CRITICAL(&lock); }
#else
void drivers_lock(void) {}
void drivers_unlock(void) {}
#endif

enum { WINDOW_US = 1000000 };

static const char *const names[DRV_COUNT] = {
    [DRV_SHIELD_MOTOR] = "shield_motor",
    [DRV_ENCODERS] = "encoders",
    [DRV_ULTRASONIC] = "ultrasonic",
    [DRV_QUAD_COLOR] = "quad_color",
    [DRV_BATTERY] = "battery",
    [DRV_CHAIN] = "chain",
    [DRV_LEDS] = "leds",
    [DRV_LCD_PINS] = "lcd_pins",
    [DRV_IMU] = "imu",
    [DRV_GAMEPAD] = "gamepad",
};

static driver_health_t rows[DRV_COUNT];
static int64_t window_start_us[DRV_COUNT];
static uint32_t window_events[DRV_COUNT];

const char *drivers_name(driver_id_t id) {
    return id < DRV_COUNT ? names[id] : "";
}

void drivers_reset(void) {
    drivers_lock();
    memset(rows, 0, sizeof(rows));
    memset(window_start_us, 0, sizeof(window_start_us));
    memset(window_events, 0, sizeof(window_events));
    drivers_unlock();
}

void drivers_set_present(driver_id_t id, bool ok, uint8_t block, uint8_t addr) {
    if (id >= DRV_COUNT) {
        return;
    }
    drivers_lock();
    rows[id].ok = ok;
    rows[id].block = block;
    rows[id].addr = addr;
    drivers_unlock();
}

void drivers_note_ok(driver_id_t id, int64_t now_us) {
    if (id >= DRV_COUNT) {
        return;
    }
    drivers_lock();
    driver_health_t *row = &rows[id];
    row->ok = true;
    ++row->events;
    row->last_us = now_us;
    if (window_start_us[id] == 0) {
        window_start_us[id] = now_us;
    }
    ++window_events[id];
    int64_t elapsed = now_us - window_start_us[id];
    if (elapsed >= WINDOW_US) {
        row->rate_mhz = (uint32_t)(((uint64_t)window_events[id] * 1000000000ull) / (uint64_t)elapsed);
        window_start_us[id] = now_us;
        window_events[id] = 0;
    }
    drivers_unlock();
}

void drivers_note_error(driver_id_t id) {
    if (id >= DRV_COUNT) {
        return;
    }
    drivers_lock();
    ++rows[id].errors;
    drivers_unlock();
}

void drivers_publish(driver_id_t id, const driver_health_t *health) {
    if (id >= DRV_COUNT) {
        return;
    }
    drivers_lock();
    rows[id] = *health;
    drivers_unlock();
}

driver_health_t drivers_get(driver_id_t id) {
    driver_health_t copy;
    memset(&copy, 0, sizeof(copy));
    if (id >= DRV_COUNT) {
        return copy;
    }
    drivers_lock();
    copy = rows[id];
    drivers_unlock();
    return copy;
}

driver_id_t drivers_for_sensor(int sensor) {
    // Order of mbuild_sensor_t: battery, left encoder, right encoder, sonar.
    switch (sensor) {
    case 0: return DRV_BATTERY;
    case 1:
    case 2: return DRV_ENCODERS;
    case 3: return DRV_ULTRASONIC;
    default: return DRV_COUNT;
    }
}
