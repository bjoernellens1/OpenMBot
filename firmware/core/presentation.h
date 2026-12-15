/* SPDX-License-Identifier: MIT */

#pragma once

#include <stdbool.h>
#include <stdint.h>

// What the robot is presenting (LEDs, eyes, quad light, screen, sound), published by the write paths
// that already run (native_core leds/sonar_eyes/color_light, status_display flush, audio) so the Link
// can report it without any hardware access. Setters are a short spinlock copy (no allocation, no
// I/O, any task); readers get a consistent copy.
enum { PRESENT_LEDS = 5, PRESENT_EYES = 8 };

typedef struct {
    uint8_t led_rgb[PRESENT_LEDS * 3];  // last accepted frame, before the global brightness
    bool led_valid;
    uint8_t eyes[PRESENT_EYES];         // 0..100 module scale
    bool eyes_valid;
    uint8_t quad_mode;                  // last colour-sensor light mode
    bool quad_valid;
    uint32_t led_counter;               // accepted LED writes
    uint32_t screen_counter;            // screen redraws (status_display flush)
    uint16_t screen_tag;                // caller-chosen content tag of the last redraw
    uint32_t sound_counter;             // sounds started (tone, PCM play, speech stream)
    uint8_t sound_kind;                 // 1 tone, 2 PCM, 3 stream
    uint16_t sound_a, sound_b;          // tone: hz, ms; PCM/stream: 0
    int64_t last_us;                    // esp_timer time of the newest change
} openmbot_presentation_t;

void openmbot_presentation_leds(const uint8_t *rgb15);
void openmbot_presentation_eyes(const uint8_t *levels8);
void openmbot_presentation_quad(uint8_t mode);
void openmbot_presentation_screen(uint16_t tag);
void openmbot_presentation_sound(uint8_t kind, uint16_t a, uint16_t b);
openmbot_presentation_t openmbot_presentation_read(void);
