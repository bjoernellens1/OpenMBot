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
// Shield command 21 encoder_motor_release: one raw 7-bit BYTE parameter, the motor port (1 or 2).
// Sent before deep sleep so the wheels are released instead of held.
size_t mbuild_frame_encoder_release(uint8_t *out, uint8_t port);

// Eye LEDs of an m_led_ultrasonic_sensor: eight raw 0..255 brightness bytes (set_led_bri).
size_t mbuild_frame_sonar_eyes(uint8_t *out, uint8_t block, const uint8_t levels[8]);
// Colour-sensor light: model is MBUILD_TYPE_DUAL_RGB or MBUILD_TYPE_QUAD_COLOR, mode 0..127.
// rgb=false sends set_light_color, rgb=true sends set_rgb_color.
size_t mbuild_frame_color_light(uint8_t *out, uint8_t block, uint16_t model, uint8_t mode, bool rgb);

/* Report mode (module pushes readings instead of answering requests). Command ids and the
 * ('BYTE','long') argument encoding are from the owner's private registry
 * (makeblock/mbuild/registry.py:76-84 for 0x630F, :341-359 for 0x6320): a raw 7-bit mode byte
 * and a period in milliseconds 7-bit expanded to five bytes. The mode byte VALUE is not in the
 * registry; MBUILD_REPORT_PERIODIC = 2 was measured on the ultrasonic (1, 3 and 0 do not push). */
enum {
    MBUILD_CMD_ULTRASONIC_REPORT = 127,
    MBUILD_CMD_QUAD_ALL_DATA_REPORT = 123,
    MBUILD_CMD_QUAD_COLOR_REPORT = 124,
    MBUILD_CMD_QUAD_OFFSET_REPORT = 125,
    MBUILD_CMD_QUAD_STATE_REPORT = 126,
    MBUILD_CMD_QUAD_INTENSITY_REPORT = 127,
    MBUILD_CMD_QUAD_GET_COLOR = 6,
    MBUILD_REPORT_OFF = 0,
    MBUILD_REPORT_ON_CHANGE = 1,  // pushes only when the value changes (quad colour; NOT seen pushing on the ultrasonic)
    MBUILD_REPORT_PERIODIC = 2,  // measured on hardware: mode 2 pushes (ultrasonic, 32 Hz at 30 ms); 0, 1, 3 do not
};
size_t mbuild_frame_report_mode(uint8_t *out, uint8_t block, uint16_t type, uint8_t command,
                                uint8_t mode, uint32_t period_ms);
// Colour-sensor light as a triple: set_rgb_color (17) with three raw 7-bit BYTEs (r, g, b). PROVISIONAL: the
// registry lists one BYTE; whether the module takes three is what the brightness probe finds out.
size_t mbuild_frame_color_rgb(uint8_t *out, uint8_t block, uint16_t model, uint8_t r, uint8_t g, uint8_t b);
// Request without parameters (e.g. quad colour get_color), same envelope as the others.
size_t mbuild_frame_query(uint8_t *out, uint8_t block, uint16_t type, uint8_t command);
// Raw command with one raw 7-bit BYTE parameter (color_light_raw exploration).
size_t mbuild_frame_byte_command(uint8_t *out, uint8_t block, uint16_t type, uint8_t command, uint8_t value);

typedef enum {
    MBUILD_MISSED,
    MBUILD_NO_ECHO,
    MBUILD_SAMPLE,
} mbuild_result_t;

// Ultrasonic get_centimeter reply payload (five 7-bit groups of a binary32, centimetres);
// shared by the polled reply and the pushed frame. Millimetres on MBUILD_SAMPLE.
mbuild_result_t mbuild_decode_sonar(const uint8_t *groups, int32_t *millimeters);

// Incremental parser for a stream of frames (F0 body F7). Feed every received byte; when it
// returns true, body[0..length) is a complete checksum-valid frame body
// (block, type, subtype, command, data..., checksum) until the next call. No allocation.
typedef struct {
    uint8_t body[MBUILD_FRAME_MAX];
    uint8_t length;
    bool in_frame;
    uint32_t bad;  // frames dropped for checksum, overflow or a stray byte
} mbuild_stream_t;
bool mbuild_stream_feed(mbuild_stream_t *stream, uint8_t byte);
