/* SPDX-License-Identifier: MIT */

#pragma once

#include <stddef.h>
#include <stdint.h>

enum { MBUILD_FRAME_MAX = 32 };

/* Each encoder writes one complete mBuild Neuron frame to out and returns its length. */
size_t mbuild_frame_car_speed(uint8_t *out, float left_rpm, float right_rpm, int32_t duration_ms);
size_t mbuild_frame_car_stop(uint8_t *out);
size_t mbuild_frame_encoder_speed(uint8_t *out, uint8_t port, float rpm);
