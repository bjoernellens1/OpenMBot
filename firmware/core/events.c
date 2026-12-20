/* SPDX-License-Identifier: MIT */
#include "events.h"

#include <stdarg.h>
#include <stdio.h>

#include "esp_heap_caps.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"

static portMUX_TYPE lock = portMUX_INITIALIZER_UNLOCKED;
static ev_ring_t ring;  // 16 x 60 B

void openmbot_event_post(uint8_t severity, const char *text) {
    portENTER_CRITICAL(&lock);
    ev_post(&ring, (uint32_t)(esp_timer_get_time() / 1000), severity, text);
    portEXIT_CRITICAL(&lock);
}

void openmbot_event_postf(uint8_t severity, const char *format, ...) {
    char text[EV_TEXT_BYTES];
    va_list args;
    va_start(args, format);
    vsnprintf(text, sizeof(text), format, args);
    va_end(args);
    openmbot_event_post(severity, text);
}

uint32_t openmbot_event_posted(void) {
    return ring.posted;
}

uint32_t openmbot_event_oldest(void) {
    portENTER_CRITICAL(&lock);
    const uint32_t oldest = ev_oldest(&ring);
    portEXIT_CRITICAL(&lock);
    return oldest;
}

int openmbot_event_get(uint32_t seq, ev_entry_t *out) {
    portENTER_CRITICAL(&lock);
    const int ok = ev_get(&ring, seq, out);
    portEXIT_CRITICAL(&lock);
    return ok;
}

unsigned openmbot_event_problems(ev_entry_t *out, unsigned max) {
    portENTER_CRITICAL(&lock);
    const unsigned count = ev_problems(&ring, out, max);
    portEXIT_CRITICAL(&lock);
    return count;
}

openmbot_mem_t openmbot_mem_snapshot(void) {
    const uint32_t internal = MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT;
    openmbot_mem_t mem = {
        .internal_free = heap_caps_get_free_size(internal),
        .internal_largest = heap_caps_get_largest_free_block(internal),
        .internal_min = heap_caps_get_minimum_free_size(internal),
        .psram_free = heap_caps_get_free_size(MALLOC_CAP_SPIRAM),
        .psram_largest = heap_caps_get_largest_free_block(MALLOC_CAP_SPIRAM),
    };
    return mem;
}
