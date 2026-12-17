/* SPDX-License-Identifier: MIT */
#include "chassis_sense.h"

#include "esp_adc/adc_oneshot.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/idf_additions.h"
#include "freertos/task.h"

#include "hw_logic.h"
#include "peripherals.h"

#define SENSE_PERIOD_MS 1000
#define SENSE_READS 16
#define SENSE_FULL_SCALE_MV 3100  // 12 dB attenuation, uncalibrated

static volatile bool kick_pending;
static int64_t last_poll_us;
static portMUX_TYPE sense_lock = portMUX_INITIALIZER_UNLOCKED;
static chassis_sense_t state = {
    // GPIO33 measured on hardware 2026-12-15 (USB attached): chassis on ~3070 mV (raw ~4060), off ~1650 mV (raw 2181).
    // use=false: GPIO33 is NOT a reliable chassis sense (on, USB unplugged reads ~1700 mV, below the threshold).
    .raw = -1, .mv = -1, .pin = 33, .threshold_mv = 2400, .high_is_on = true, .use = false,
};
static volatile bool kick_done;

// The unit is created and deleted per sample, so MicroPython's machine.ADC (which holds ADC1 while an ADC
// object exists) only blocks the sense, never the other way round. No allocation outside this 1 Hz task.
static bool sample_once(int pin, int32_t *raw_out) {
    adc_unit_t unit;
    adc_channel_t channel;
    if (adc_oneshot_io_to_channel(pin, &unit, &channel) != ESP_OK || unit != ADC_UNIT_1) {
        return false;
    }
    adc_oneshot_unit_handle_t handle;
    const adc_oneshot_unit_init_cfg_t init = {.unit_id = ADC_UNIT_1};
    if (adc_oneshot_new_unit(&init, &handle) != ESP_OK) {
        return false;
    }
    const adc_oneshot_chan_cfg_t config = {.atten = ADC_ATTEN_DB_12, .bitwidth = ADC_BITWIDTH_12};
    bool ok = adc_oneshot_config_channel(handle, channel, &config) == ESP_OK;
    int32_t sum = 0;
    for (int i = 0; ok && i < SENSE_READS; ++i) {
        int value = 0;
        ok = adc_oneshot_read(handle, channel, &value) == ESP_OK;
        sum += value;
    }
    adc_oneshot_del_unit(handle);
    if (ok) {
        *raw_out = sum / SENSE_READS;
    }
    return ok;
}

static bool sample_and_publish(void) {
    int pin;
    portENTER_CRITICAL(&sense_lock);
    pin = state.pin;
    portEXIT_CRITICAL(&sense_lock);
    int32_t raw = 0;
    const bool ok = sample_once(pin, &raw);
    portENTER_CRITICAL(&sense_lock);
    if (ok) {
        state.raw = raw;
        state.mv = raw * SENSE_FULL_SCALE_MV / 4095;
        state.sample_us = esp_timer_get_time();
        ++state.samples;
    } else {
        ++state.errors;
    }
    portEXIT_CRITICAL(&sense_lock);
    return ok;
}

// Called by the peripheral task (peripherals.c, wakes at least every 200 ms): samples once per second, or at once
// after a kick. There is no task of its own (a 3 KB internal stack saved, docs/MEMORY.md).
void openmbot_chassis_sense_poll(int64_t now_us) {
    if (!kick_pending && now_us - last_poll_us < SENSE_PERIOD_MS * 1000LL) {
        return;
    }
    last_poll_us = now_us;
    sample_and_publish();
    if (kick_pending) {
        kick_pending = false;
        kick_done = true;
    }
}

chassis_sense_t openmbot_chassis_sense(void) {
    chassis_sense_t copy;
    portENTER_CRITICAL(&sense_lock);
    copy = state;
    portEXIT_CRITICAL(&sense_lock);
    copy.valid = copy.sample_us != 0 && esp_timer_get_time() - copy.sample_us < 5000000;
    return copy;
}

bool openmbot_chassis_sense_config(int pin, int threshold_mv, int high_is_on, int use) {
    if (pin >= 0) {
        adc_unit_t unit;
        adc_channel_t channel;
        if (adc_oneshot_io_to_channel(pin, &unit, &channel) != ESP_OK || unit != ADC_UNIT_1) {
            return false;
        }
    }
    portENTER_CRITICAL(&sense_lock);
    if (pin >= 0 && pin != state.pin) {
        state.pin = pin;
        state.raw = state.mv = -1;
        state.sample_us = 0;
    }
    if (threshold_mv >= 0) {
        state.threshold_mv = threshold_mv;
    }
    if (high_is_on >= 0) {
        state.high_is_on = high_is_on != 0;
    }
    if (use >= 0) {
        state.use = use != 0;
    }
    portEXIT_CRITICAL(&sense_lock);
    return true;
}

bool openmbot_chassis_sense_kick(void) {
    kick_done = false;
    kick_pending = true;
    openmbot_peripherals_wake();
    for (int waited = 0; !kick_done && waited < 500; waited += 10) {
        vTaskDelay(pdMS_TO_TICKS(10));
    }
    return kick_done && openmbot_chassis_sense().valid;
}
