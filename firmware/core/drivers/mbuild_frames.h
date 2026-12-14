/* SPDX-License-Identifier: MIT */

#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

enum { MBUILD_FRAME_MAX = 32 };

// mBuild module types (frame type hi/lo).
enum {
    MBUILD_TYPE_LED_ULTRASONIC = 0x630f,
    MBUILD_TYPE_DUAL_RGB = 0x6311,
    MBUILD_TYPE_QUAD_COLOR = 0x6320,
};

/* Each encoder writes one complete mBuild Neuron frame to out and returns its length. */
size_t mbuild_frame_car_speed(uint8_t *out, float left_rpm, float right_rpm, int32_t duration_ms);
size_t mbuild_frame_car_stop(uint8_t *out);
size_t mbuild_frame_encoder_speed(uint8_t *out, uint8_t port, float rpm);

// Eye LEDs of an m_led_ultrasonic_sensor: eight raw 0..255 brightness bytes (set_led_bri).
size_t mbuild_frame_sonar_eyes(uint8_t *out, uint8_t block, const uint8_t levels[8]);
// Colour-sensor light: model is MBUILD_TYPE_DUAL_RGB or MBUILD_TYPE_QUAD_COLOR, mode 0..127.
// rgb=false sends set_light_color, rgb=true sends set_rgb_color.
size_t mbuild_frame_color_light(uint8_t *out, uint8_t block, uint16_t model, uint8_t mode, bool rgb);
