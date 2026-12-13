/* SPDX-License-Identifier: MIT */
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

enum { LCD_WIDTH = 128, LCD_HEIGHT = 128, LCD_DMA_BYTES = 2048 };
enum { LCD_INVALID_RECTANGLE = -2 };

typedef struct {
    uint16_t x;
    uint16_t y;
    uint16_t width;
    uint16_t height;
} openmbot_rect_t;

typedef int (*openmbot_lcd_transfer_t)(void *context, bool data, const uint8_t *bytes, size_t count);

/* A zero sink return advances the transfer. Any other result stops the redraw. */
int openmbot_lcd_redraw(openmbot_rect_t rect, const uint8_t *pixels, size_t count,
    uint8_t staging[LCD_DMA_BYTES], openmbot_lcd_transfer_t transfer, void *context);
