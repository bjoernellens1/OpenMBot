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

static uint8_t *begin(uint8_t *out, uint8_t command) {
    static const uint8_t header[] = {0xf0, 0x01, 0x67, 0x07};
    memcpy(out, header, sizeof(header));
    out[sizeof(header)] = command;
    return out + sizeof(header) + 1;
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
