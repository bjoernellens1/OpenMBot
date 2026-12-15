/* SPDX-License-Identifier: MIT */
// Chassis-rail sense (docs/POWER.md "Shield recovery"): an ADC1 pin that may reflect whether the chassis
// switch is on. Which pin and polarity is unconfirmed on hardware: the default is GPIO32 (148 mV off vs
// 507 mV on in one probe, but the 16-bit means of both states were equal), GPIO33 is the other candidate.
// The reading is always published; the shield classifier only uses it while `use` is set.
#pragma once

#include <stdbool.h>
#include <stdint.h>

typedef struct {
    bool valid;            // a sample was taken within the last 5 s
    int32_t raw;           // mean of 16 raw 12-bit reads (0..4095), -1 = never sampled
    int32_t mv;            // raw scaled over 0..3100 mV (12 dB, uncalibrated, about +-10 %)
    int64_t sample_us;
    uint32_t samples;
    uint32_t errors;       // the ADC unit could not be created (MicroPython's machine.ADC holds it) or read
    int pin;
    int32_t threshold_mv;
    bool high_is_on;
    bool use;              // the classifier trusts this sense
} chassis_sense_t;

// Sampling runs inside the peripheral task: it calls this on every wake-up (rate-limited to 1 Hz inside).
void openmbot_chassis_sense_poll(int64_t now_us);
chassis_sense_t openmbot_chassis_sense(void);
// Any argument < 0 keeps the current value (use / high_is_on: 0 or 1). False for a pin that is not an ADC1 pin.
bool openmbot_chassis_sense_config(int pin, int threshold_mv, int high_is_on, int use);
// Take a fresh sample now (hardware reset step "mic_adc": the unit is released and created again).
bool openmbot_chassis_sense_kick(void);
