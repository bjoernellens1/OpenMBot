/* SPDX-License-Identifier: MIT */
#include <inttypes.h>
#include <stdio.h>

#include "driver/gpio.h"
#include "driver/i2s_std.h"
#include "esp_adc/adc_oneshot.h"
#include "esp_heap_caps.h"
#include "ulp.h"
#include "ulp_ambient_wake.h"

#include "himem_probe.h"
#include "lcd_dma.h"

extern const uint8_t ulp_binary_start[] asm("_binary_ulp_ambient_wake_bin_start");
extern const uint8_t ulp_binary_end[] asm("_binary_ulp_ambient_wake_bin_end");

#if OPENMBOT_SIM_BOARD_IO
bool openmbot_emulated_board_io(const i2s_std_gpio_config_t *mic);
bool openmbot_emulated_board_resume(bool ulp_disarmed);
#endif

typedef struct {
    unsigned commands;
    unsigned data_bytes;
    unsigned largest;
} lcd_trace_t;

static int inspect_transfer(void *context, bool data, const uint8_t *bytes, size_t count) {
    lcd_trace_t *trace = context;
    if (!data) {
        ++trace->commands;
    } else {
        trace->data_bytes += count;
        if (count > trace->largest) {
            trace->largest = count;
        }
    }
    return 0;
}

void app_main(void) {
    #if OPENMBOT_SIM_BOARD_IO
    if (openmbot_emulated_board_resume((ulp_wake_armed & 0xffff) == 0)) {
        return;
    }
    #endif
    // The witness compiles the pin-routing fields without activating audio drivers.
    const i2s_std_gpio_config_t mic = {
        .mclk = GPIO_NUM_0,
        .bclk = GPIO_NUM_13,
        .ws = GPIO_NUM_14,
        .dout = I2S_GPIO_UNUSED,
        .din = GPIO_NUM_35,
    };
    _Static_assert(GPIO_IS_VALID_OUTPUT_GPIO(0) && GPIO_IS_VALID_OUTPUT_GPIO(13)
        && GPIO_IS_VALID_OUTPUT_GPIO(14) && GPIO_IS_VALID_GPIO(35)
        && !GPIO_IS_VALID_OUTPUT_GPIO(35), "CyberPi microphone routing");
    const int speaker_dac_gpio = 26;
    printf("BOARD_AUDIO dac_gpio=%d mic_mclk=%d mic_bclk=%d mic_ws=%d mic_din=%d\n",
        speaker_dac_gpio, mic.mclk, mic.bclk, mic.ws, mic.din);

    static const uint8_t pixels[16 * 16 * 2];
    uint8_t *staging = heap_caps_malloc(LCD_DMA_BYTES, MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL);
    lcd_trace_t trace = {0};
    int redraw = openmbot_lcd_redraw((openmbot_rect_t){ .x = 112, .y = 112, .width = 16, .height = 16 },
        pixels, sizeof(pixels), staging, inspect_transfer, &trace);
    heap_caps_free(staging);
    printf("BOARD_LCD rc=%d commands=%u data_bytes=%u max_transfer=%u\n",
        redraw, trace.commands, trace.data_bytes, trace.largest);

    openmbot_himem_report_t himem = openmbot_himem_probe();
    printf("BOARD_HIMEM psram=%zu high=%zu free=%zu free_after=%zu window=%zu banks=%u rc=%d\n",
        himem.psram_bytes, himem.high_bytes, himem.free_bytes, himem.free_after,
        himem.window_bytes, himem.banks, himem.result);

    size_t binary_bytes = ulp_binary_end - ulp_binary_start;
    int gpio = -1;
    esp_err_t mapping = adc_oneshot_channel_to_io(ADC_UNIT_1, ADC_CHANNEL_5, &gpio);
    esp_err_t loaded = ulp_load_binary(0, ulp_binary_start, binary_bytes / sizeof(uint32_t));
    printf("BOARD_ULP gpio=%d binary_bytes=%zu load_rc=%d heartbeat=%" PRIu32
        " armed=%" PRIu32 " wakes=%" PRIu32 "\n", gpio, binary_bytes, loaded,
        ulp_heartbeat & 0xffff, ulp_wake_armed & 0xffff, ulp_wake_count & 0xffff);
    bool good = redraw == 0 && trace.commands == 3 && trace.data_bytes == 520 && trace.largest == 512
        && mapping == ESP_OK && gpio == 33 && loaded == ESP_OK && (ulp_wake_armed & 0xffff) == 0
        && (!himem.banks || (himem.result == ESP_OK && himem.free_after == himem.free_bytes));
    #if OPENMBOT_SIM_BOARD_IO
    good = openmbot_emulated_board_io(&mic) && good;
    #endif
    printf("BOARD_DONE failures=%d\n", !good);
}
