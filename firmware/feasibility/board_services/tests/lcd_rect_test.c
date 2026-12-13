/* SPDX-License-Identifier: MIT */
#include "lcd_rect.h"

#include <assert.h>
#include <string.h>

typedef struct {
    uint8_t bytes[4096];
    bool data[16];
    size_t lengths[16];
    size_t calls;
    size_t written;
    size_t fail_at;
} trace_t;

static int send(void *context, bool data, const uint8_t *bytes, size_t count) {
    trace_t *trace = context;
    assert(trace->calls < 16 && trace->written + count <= sizeof(trace->bytes));
    trace->data[trace->calls] = data;
    trace->lengths[trace->calls++] = count;
    memcpy(trace->bytes + trace->written, bytes, count);
    trace->written += count;
    return trace->calls == trace->fail_at ? -17 : 0;
}

int main(void) {
    uint8_t staging[LCD_DMA_BYTES];
    uint8_t one[] = {0xf8, 0x00};
    trace_t trace = {0};
    assert(openmbot_lcd_redraw((openmbot_rect_t){127, 127, 1, 1}, one, sizeof(one),
        staging, send, &trace) == 0);
    const uint8_t expected[] = {0x2a, 0, 130, 0, 130, 0x2b, 0, 129, 0, 129, 0x2c, 0xf8, 0};
    assert(trace.calls == 6 && trace.written == sizeof(expected));
    assert(memcmp(trace.bytes, expected, sizeof(expected)) == 0);
    assert(!trace.data[0] && trace.data[1] && !trace.data[2] && trace.data[3]
        && !trace.data[4] && trace.data[5]);

    uint8_t pixels[37 * 29 * 2];
    for (size_t i = 0; i < sizeof(pixels); ++i) {
        pixels[i] = i & 0xff;
    }
    trace = (trace_t){0};
    assert(openmbot_lcd_redraw((openmbot_rect_t){1, 2, 37, 29}, pixels, sizeof(pixels),
        staging, send, &trace) == 0);
    assert(trace.calls == 8);
    assert(trace.lengths[5] == LCD_DMA_BYTES && trace.lengths[6] == 96 && trace.lengths[7] == 2);
    assert(trace.written == 11 + sizeof(pixels));
    assert(memcmp(trace.bytes + 11, pixels, sizeof(pixels)) == 0);

    trace = (trace_t){0};
    assert(openmbot_lcd_redraw((openmbot_rect_t){127, 127, 2, 1}, one, sizeof(one),
        staging, send, &trace) == LCD_INVALID_RECTANGLE);
    assert(openmbot_lcd_redraw((openmbot_rect_t){0, 0, 1, 1}, one, 1,
        staging, send, &trace) == LCD_INVALID_RECTANGLE);
    assert(trace.calls == 0);

    trace.fail_at = 3;
    assert(openmbot_lcd_redraw((openmbot_rect_t){0, 0, 1, 1}, one, sizeof(one),
        staging, send, &trace) == -17);
    assert(trace.calls == 3);
}
