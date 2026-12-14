/* SPDX-License-Identifier: MIT */

/* Pure DualShock 4 Bluetooth report codec: input reports 0x01 (simple, before the first output
 * report) and 0x11 (full), and output report 0x11 (lightbar, rumble, report interval). No ESP-IDF
 * or heap dependency, so tests/test_gamepad_bluedroid.py compiles it with the host compiler and
 * checks golden reports. Layouts follow the public Linux hid-playstation / hid-sony documentation;
 * the code is written for OpenMBot. Button and axis encodings match gamepad.h (stick -512..511, trigger
 * 0..1023, D-pad and button bits as in Bluepad32) so gamepad_logic.h applies unchanged. */
#pragma once

#include <stddef.h>
#include <stdint.h>

#define DS4_REPORT_SIMPLE 0x01
#define DS4_REPORT_FULL 0x11
#define DS4_OUTPUT_LEN 78          /* report id + 73 data bytes + CRC32, without the 0xA2 transaction header */

/* D-pad bits (gamepad.h dpad) */
#define DS4_DPAD_UP 0x01
#define DS4_DPAD_DOWN 0x02
#define DS4_DPAD_RIGHT 0x04
#define DS4_DPAD_LEFT 0x08
/* Button bits (gamepad.h buttons) */
#define DS4_BTN_CROSS 0x0001
#define DS4_BTN_CIRCLE 0x0002
#define DS4_BTN_SQUARE 0x0004
#define DS4_BTN_TRIANGLE 0x0008
#define DS4_BTN_L1 0x0010
#define DS4_BTN_R1 0x0020
#define DS4_BTN_L2 0x0040
#define DS4_BTN_R2 0x0080
#define DS4_BTN_L3 0x0100
#define DS4_BTN_R3 0x0200
/* Misc bits (gamepad.h misc) */
#define DS4_MISC_PS 0x01
#define DS4_MISC_SHARE 0x02
#define DS4_MISC_OPTIONS 0x04
#define DS4_MISC_TOUCHPAD 0x08

typedef struct {
    int32_t lx, ly, rx, ry;  /* -512..508, up is negative */
    int32_t l2, r2;          /* 0..1020 */
    uint8_t dpad;
    uint8_t misc;
    uint16_t buttons;
} ds4_input_t;

static inline int32_t ds4_stick(uint8_t raw) {
    return ((int32_t)raw - 128) * 4;
}

static inline uint8_t ds4_dpad_from_hat(uint8_t hat) {
    static const uint8_t table[8] = {
        DS4_DPAD_UP, DS4_DPAD_UP | DS4_DPAD_RIGHT, DS4_DPAD_RIGHT, DS4_DPAD_DOWN | DS4_DPAD_RIGHT,
        DS4_DPAD_DOWN, DS4_DPAD_DOWN | DS4_DPAD_LEFT, DS4_DPAD_LEFT, DS4_DPAD_UP | DS4_DPAD_LEFT,
    };
    return hat < 8 ? table[hat] : 0;
}

/* Parses an interrupt-channel input report. `data` starts at the report id; a leading 0xA1 DATA|INPUT
 * transaction header is skipped when a stack leaves it in. Returns the report id, or 0 when the report is
 * not a usable input report (unknown id, too short). `out` is only written for a usable report. */
static inline uint8_t ds4_parse_input(const uint8_t *data, size_t len, ds4_input_t *out) {
    if (len > 0 && data[0] == 0xA1) {
        ++data;
        --len;
    }
    if (len < 1) {
        return 0;
    }
    size_t base;
    if (data[0] == DS4_REPORT_FULL) {
        base = 3;  /* id, two header bytes, then the common block */
    } else if (data[0] == DS4_REPORT_SIMPLE) {
        base = 1;
    } else {
        return 0;
    }
    if (len < base + 9) {
        return 0;
    }
    const uint8_t *c = data + base;  /* x y rx ry buttons[3] l2 r2 */
    uint8_t face = c[4], shoulder = c[5], system = c[6];
    out->lx = ds4_stick(c[0]);
    out->ly = ds4_stick(c[1]);
    out->rx = ds4_stick(c[2]);
    out->ry = ds4_stick(c[3]);
    out->l2 = (int32_t)c[7] * 4;
    out->r2 = (int32_t)c[8] * 4;
    out->dpad = ds4_dpad_from_hat(face & 0x0F);
    uint16_t buttons = 0;
    if (face & 0x20) buttons |= DS4_BTN_CROSS;
    if (face & 0x40) buttons |= DS4_BTN_CIRCLE;
    if (face & 0x10) buttons |= DS4_BTN_SQUARE;
    if (face & 0x80) buttons |= DS4_BTN_TRIANGLE;
    if (shoulder & 0x01) buttons |= DS4_BTN_L1;
    if (shoulder & 0x02) buttons |= DS4_BTN_R1;
    if (shoulder & 0x04) buttons |= DS4_BTN_L2;
    if (shoulder & 0x08) buttons |= DS4_BTN_R2;
    if (shoulder & 0x40) buttons |= DS4_BTN_L3;
    if (shoulder & 0x80) buttons |= DS4_BTN_R3;
    out->buttons = buttons;
    uint8_t misc = 0;
    if (system & 0x01) misc |= DS4_MISC_PS;
    if (shoulder & 0x10) misc |= DS4_MISC_SHARE;
    if (shoulder & 0x20) misc |= DS4_MISC_OPTIONS;
    if (system & 0x02) misc |= DS4_MISC_TOUCHPAD;
    out->misc = misc;
    return data[0];
}

/* CRC-32 (reflected, polynomial 0xEDB88320) as used by the DS4 Bluetooth reports. Bitwise, because it only
 * runs when an output report is built (mode changes), never per input report. */
static inline uint32_t ds4_crc32(uint32_t crc, const uint8_t *data, size_t len) {
    crc = ~crc;
    for (size_t i = 0; i < len; ++i) {
        crc ^= data[i];
        for (int bit = 0; bit < 8; ++bit) {
            crc = (crc >> 1) ^ (0xEDB88320u & (uint32_t)-(int32_t)(crc & 1));
        }
    }
    return ~crc;
}

/* Output report 0x11 for the interrupt channel, without the 0xA2 header the HID layer prepends:
 * id, byte 1 = `poll_flags` (0xC0 | interval ms, gamepad_logic.h gp_ds4_poll_flags), byte 3 = valid flags
 * (rumble, lightbar, flash), motors, lightbar RGB, then CRC32 over 0xA2 + bytes 0..73 (little endian). */
static inline void ds4_build_output(uint8_t out[DS4_OUTPUT_LEN], uint8_t poll_flags, uint8_t red, uint8_t green,
                                    uint8_t blue, uint8_t rumble_small, uint8_t rumble_large) {
    for (size_t i = 0; i < DS4_OUTPUT_LEN; ++i) {
        out[i] = 0;
    }
    out[0] = DS4_REPORT_FULL;
    out[1] = poll_flags;
    out[3] = 0x07;  /* motors, lightbar, flash */
    out[6] = rumble_small;
    out[7] = rumble_large;
    out[8] = red;
    out[9] = green;
    out[10] = blue;
    uint8_t header = 0xA2;
    uint32_t crc = ds4_crc32(ds4_crc32(0, &header, 1), out, DS4_OUTPUT_LEN - 4);  /* calls chain */
    out[DS4_OUTPUT_LEN - 4] = (uint8_t)crc;
    out[DS4_OUTPUT_LEN - 3] = (uint8_t)(crc >> 8);
    out[DS4_OUTPUT_LEN - 2] = (uint8_t)(crc >> 16);
    out[DS4_OUTPUT_LEN - 1] = (uint8_t)(crc >> 24);
}
