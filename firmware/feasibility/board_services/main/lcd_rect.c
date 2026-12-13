/* SPDX-License-Identifier: MIT */
#include "lcd_rect.h"

#include <string.h>

enum { COLUMN_BASE = 3, ROW_BASE = 2, SET_COLUMNS = 0x2a, SET_ROWS = 0x2b, WRITE_PIXELS = 0x2c };

static int range(openmbot_lcd_transfer_t transfer, void *context, uint8_t command,
        uint16_t first, uint16_t last) {
    const uint8_t data[] = { first >> 8, first & 0xff, last >> 8, last & 0xff };
    int result = transfer(context, false, &command, sizeof(command));
    return result == 0 ? transfer(context, true, data, sizeof(data)) : result;
}

int openmbot_lcd_redraw(openmbot_rect_t rect, const uint8_t *pixels, size_t count,
        uint8_t staging[LCD_DMA_BYTES], openmbot_lcd_transfer_t transfer, void *context) {
    if (rect.x >= LCD_WIDTH || rect.y >= LCD_HEIGHT || rect.width == 0 || rect.height == 0
            || rect.width > LCD_WIDTH - rect.x || rect.height > LCD_HEIGHT - rect.y
            || count != (size_t)rect.width * rect.height * 2 || !pixels || !staging || !transfer) {
        return LCD_INVALID_RECTANGLE;
    }

    uint16_t column = COLUMN_BASE + rect.x;
    uint16_t row = ROW_BASE + rect.y;
    const uint8_t write = WRITE_PIXELS;
    int result = range(transfer, context, SET_COLUMNS, column, column + rect.width - 1);
    if (result == 0) {
        result = range(transfer, context, SET_ROWS, row, row + rect.height - 1);
    }
    if (result == 0) {
        result = transfer(context, false, &write, sizeof(write));
    }
    while (result == 0 && count != 0) {
        size_t chunk = count < LCD_DMA_BYTES ? count : LCD_DMA_BYTES;
        if (chunk > 4) {
            chunk &= ~(size_t)3;
        }
        memcpy(staging, pixels, chunk);
        result = transfer(context, true, staging, chunk);
        pixels += chunk;
        count -= chunk;
    }
    return result;
}
