/* SPDX-License-Identifier: MIT */

#include <string.h>

#include "mbuild_frames.h"

/* Envelope and 7-bit parameter encoding follow Makeblock neuron-engine (MIT). */

static uint8_t *put_groups(uint8_t *out, uint32_t value, unsigned count) {
    for (unsigned i = 0; i < count; ++i) {
        *out++ = (value >> (7 * i)) & 0x7f;
    }
    return out;
}

static uint8_t *put_float(uint8_t *out, float value) {
    uint32_t bits;
    memcpy(&bits, &value, sizeof(bits));
    return put_groups(out, bits, 5);
}

static size_t finish(uint8_t *frame, uint8_t *end) {
    unsigned checksum = 0;
    for (const uint8_t *p = frame + 1; p < end; ++p) {
        checksum += *p;
    }
    *end++ = checksum & 0x7f;
    *end++ = 0xf7;
    return end - frame;
}

static uint8_t *begin_for(uint8_t *out, uint8_t block, uint16_t type, uint8_t command) {
    *out++ = 0xf0;
    *out++ = block & 0x7f;
    *out++ = (type >> 8) & 0x7f;
    *out++ = type & 0x7f;
    *out++ = command & 0x7f;
    return out;
}

static uint8_t *begin(uint8_t *out, uint8_t command) {
    return begin_for(out, 0x01, 0x6707, command);
}

size_t mbuild_frame_car_speed(uint8_t *out, float left_rpm, float right_rpm, int32_t duration_ms) {
    uint8_t *end = begin(out, 0x05);
    end = put_float(end, left_rpm);
    end = put_float(end, right_rpm);
    end = put_groups(end, (uint32_t)duration_ms, 5);
    end = put_groups(end, 0, 2); // reserved SHORT
    end = put_groups(end, 0, 2); // ramp SHORT
    return finish(out, end);
}

size_t mbuild_frame_car_stop(uint8_t *out) {
    uint8_t *end = put_groups(begin(out, 0x09), 0, 2);
    return finish(out, end);
}

size_t mbuild_frame_encoder_speed(uint8_t *out, uint8_t port, float rpm) {
    uint8_t *end = begin(out, 0x13);
    *end++ = port & 0x7f;
    end = put_float(end, rpm);
    return finish(out, end);
}

/* Module lights. Command ids and argument types are from the owner's private registry
 * (makeblock/mbuild/registry.py:76-90 for 0x630F, :91-113 and :341-363 for 0x6311/0x6320).
 * No light has been observed on hardware; see docs/LED.md. */

size_t mbuild_frame_sonar_eyes(uint8_t *out, uint8_t block, const uint8_t levels[8]) {
    // set_led_bri (command 2): eight 'byte' parameters, each 7-bit expanded to two bytes.
    uint8_t *end = begin_for(out, block, MBUILD_TYPE_LED_ULTRASONIC, 0x02);
    for (unsigned i = 0; i < 8; ++i) {
        end = put_groups(end, levels[i], 2);
    }
    return finish(out, end);
}

size_t mbuild_frame_color_light(uint8_t *out, uint8_t block, uint16_t model, uint8_t mode, bool rgb) {
    // set_light_color (16) / set_rgb_color (17): one raw 'BYTE' parameter, valid below 128.
    uint8_t *end = begin_for(out, block, model, rgb ? 0x11 : 0x10);
    *end++ = mode & 0x7f;
    return finish(out, end);
}
