/* SPDX-License-Identifier: MIT */
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "mbuild_frames.h"

/* Driver registry: one row of health per hardware driver (docs/DRIVERS.md). Writers are the
 * owning tasks; readers copy a row under a short critical section. Pure C, no allocation, so
 * the same file builds on the host for tests/test_drivers_registry.py. */
typedef enum {
    DRV_SHIELD_MOTOR,
    DRV_ENCODERS,
    DRV_ULTRASONIC,
    DRV_QUAD_COLOR,
    DRV_BATTERY,
    DRV_CHAIN,
    DRV_LEDS,
    DRV_LCD_PINS,
    DRV_IMU,
    DRV_GAMEPAD,
    DRV_COUNT,
} driver_id_t;

typedef struct {
    bool ok;            // last operation succeeded / device present
    uint8_t block;      // mBuild block (0 = n/a)
    uint8_t addr;       // I2C address (0 = n/a)
    uint32_t errors;
    uint32_t events;    // good operations since boot
    uint32_t rate_mhz;  // events per second x 1000, over the last full window
    int64_t last_us;    // time of the last good event (0 = never)
} driver_health_t;

const char *drivers_name(driver_id_t id);
void drivers_reset(void);
// Mark presence and addressing (enumeration, bus init).
void drivers_set_present(driver_id_t id, bool ok, uint8_t block, uint8_t addr);
void drivers_note_ok(driver_id_t id, int64_t now_us);
void drivers_note_error(driver_id_t id);
// Overwrite a row from a driver that keeps its own counters (pull model: IMU, LEDs).
void drivers_publish(driver_id_t id, const driver_health_t *health);
driver_health_t drivers_get(driver_id_t id);
// Sensor-to-driver mapping for the acquisition loop (encoders share one driver).
driver_id_t drivers_for_sensor(int sensor);

// Short critical section shared by the drivers' cross-task state (spinlock on the target).
void drivers_lock(void);
void drivers_unlock(void);
