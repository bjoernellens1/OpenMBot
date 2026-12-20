/* SPDX-License-Identifier: MIT */

#include <string.h>

#include "esp_attr.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "presentation.h"

static DRAM_ATTR portMUX_TYPE lock = portMUX_INITIALIZER_UNLOCKED;
static DRAM_ATTR openmbot_presentation_t state;

void openmbot_presentation_leds(const uint8_t *rgb15) {
    const int64_t now = esp_timer_get_time();
    portENTER_CRITICAL(&lock);
    memcpy(state.led_rgb, rgb15, sizeof(state.led_rgb));
    state.led_valid = true;
    ++state.led_counter;
    state.last_us = now;
    portEXIT_CRITICAL(&lock);
}

void openmbot_presentation_eyes(const uint8_t *levels8) {
    const int64_t now = esp_timer_get_time();
    portENTER_CRITICAL(&lock);
    memcpy(state.eyes, levels8, sizeof(state.eyes));
    state.eyes_valid = true;
    state.last_us = now;
    portEXIT_CRITICAL(&lock);
}

void openmbot_presentation_quad(uint8_t mode) {
    const int64_t now = esp_timer_get_time();
    portENTER_CRITICAL(&lock);
    state.quad_mode = mode;
    state.quad_valid = true;
    state.last_us = now;
    portEXIT_CRITICAL(&lock);
}

void openmbot_presentation_screen(uint16_t tag) {
    const int64_t now = esp_timer_get_time();
    portENTER_CRITICAL(&lock);
    state.screen_tag = tag;
    ++state.screen_counter;
    state.last_us = now;
    portEXIT_CRITICAL(&lock);
}

void openmbot_presentation_sound(uint8_t kind, uint16_t a, uint16_t b) {
    const int64_t now = esp_timer_get_time();
    portENTER_CRITICAL(&lock);
    state.sound_kind = kind;
    state.sound_a = a;
    state.sound_b = b;
    ++state.sound_counter;
    state.last_us = now;
    portEXIT_CRITICAL(&lock);
}

openmbot_presentation_t openmbot_presentation_read(void) {
    portENTER_CRITICAL(&lock);
    const openmbot_presentation_t copy = state;
    portEXIT_CRITICAL(&lock);
    return copy;
}
