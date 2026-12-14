/* SPDX-License-Identifier: MIT */

#include <inttypes.h>
#include <stdio.h>

#include "driver/i2s_std.h"
#include "driver/uart.h"
#include "esp_attr.h"
#include "esp_sleep.h"
#include "esp_system.h"
#include "freertos/FreeRTOS.h"

#include "lcd_dma.h"

enum {
    BOARD_I2C_SCL = 18,
    BOARD_I2C_SDA = 19,
    TEST_PIXELS = 33 * 33,
    MIC_RATE = 160000,
    MIC_TEST_FRAMES = 256,
    MIC_PATTERN_FRAMES = 16,
    TIMER_WAKE_US = 50000,
    RTC_MARKER = 0x4d425438,
};

static RTC_DATA_ATTR uint32_t retained_marker;

static esp_err_t wait_for_fixture(uint8_t *start) {
    esp_err_t result = uart_driver_install(UART_NUM_0, 256, 0, 0, NULL, 0);
    if (result != ESP_OK) {
        return result;
    }
    printf("BOARD_IO_READY\n");
    fflush(stdout);
    int bytes = uart_read_bytes(UART_NUM_0, start, 1, pdMS_TO_TICKS(7000));
    esp_err_t released = uart_driver_delete(UART_NUM_0);
    return bytes == 1 ? released : ESP_ERR_TIMEOUT;
}

static esp_err_t lcd_transfer(void) {
    const i2c_master_bus_config_t bus_config = {
        .i2c_port = I2C_NUM_1, .scl_io_num = BOARD_I2C_SCL, .sda_io_num = BOARD_I2C_SDA,
        .clk_source = I2C_CLK_SRC_DEFAULT, .glitch_ignore_cnt = 7, .flags.enable_internal_pullup = true,
    };
    const i2c_device_config_t expander_config = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7, .device_address = LCD_EXPANDER_ADDR, .scl_speed_hz = 400000,
    };
    i2c_master_bus_handle_t bus = NULL;
    i2c_master_dev_handle_t expander = NULL;
    spi_device_handle_t spi = NULL;
    openmbot_lcd_dma_t lcd = {0};
    esp_err_t result = i2c_new_master_bus(&bus_config, &bus);
    if (result == ESP_OK) {
        result = i2c_master_bus_add_device(bus, &expander_config, &expander);
    }
    if (result == ESP_OK) {
        result = openmbot_lcd_spi_open(&spi);
    }
    if (result == ESP_OK) {
        result = openmbot_lcd_dma_attach(&lcd, spi, expander);
    }
    if (result == ESP_OK) {
        static uint8_t pixels[2 * TEST_PIXELS];
        for (size_t i = 0; i < sizeof(pixels); ++i) {
            pixels[i] = (uint8_t)(i * 29 + 7);
        }
        result = openmbot_lcd_dma_redraw(&lcd, (openmbot_rect_t){ .x = 9, .y = 3, .width = 33, .height = 33 },
                                       pixels, sizeof(pixels));
    }
    openmbot_lcd_dma_detach(&lcd);
    if (spi != NULL) {
        openmbot_lcd_spi_close(spi);
    }
    if (expander != NULL) {
        i2c_master_bus_rm_device(expander);
    }
    if (bus != NULL) {
        i2c_del_master_bus(bus);
    }
    return result;
}

typedef struct {
    uint64_t sum_squares;
    unsigned peak;
    unsigned full_scale;
} mic_features_t;

static unsigned inspect_microphone(const int16_t pcm[][2], unsigned frames, mic_features_t slots[2]) {
    // The source is periodic. Use its left-slot impulse to find the start of the period.
    unsigned phase = 0;
    for (unsigned i = 0; i < frames && i < MIC_PATTERN_FRAMES; ++i) {
        if (pcm[i][0] == INT16_MIN) {
            phase = (MIC_PATTERN_FRAMES - i) % MIC_PATTERN_FRAMES;
            break;
        }
    }

    unsigned errors = 0;
    for (unsigned i = 0; i < frames; ++i) {
        const unsigned position = (i + phase) % MIC_PATTERN_FRAMES;
        const int16_t left = position == 0 ? INT16_MIN : 0;
        const int16_t right = position < MIC_PATTERN_FRAMES / 2 ? 8192 : -8192;
        errors += pcm[i][0] != left || pcm[i][1] != right;
        for (unsigned slot = 0; slot < 2; ++slot) {
            const int32_t sample = pcm[i][slot];
            const unsigned magnitude = sample < 0 ? -sample : sample;
            slots[slot].sum_squares += (uint64_t)(sample * sample);
            if (magnitude > slots[slot].peak) {
                slots[slot].peak = magnitude;
            }
            slots[slot].full_scale += sample == INT16_MIN || sample == INT16_MAX;
        }
    }
    return errors;
}

static bool microphone_transfer(const i2s_std_gpio_config_t *mic) {
    i2s_chan_config_t channel = I2S_CHANNEL_DEFAULT_CONFIG(I2S_NUM_1, I2S_ROLE_MASTER);
    channel.dma_frame_num = 128;
    const i2s_std_config_t config = {
        .clk_cfg = I2S_STD_CLK_DEFAULT_CONFIG(MIC_RATE),
        .slot_cfg = I2S_STD_PHILIPS_SLOT_DEFAULT_CONFIG(I2S_DATA_BIT_WIDTH_16BIT, I2S_SLOT_MODE_STEREO),
        .gpio_cfg = *mic,
    };
    static int16_t pcm[MIC_TEST_FRAMES][2];
    i2s_chan_handle_t rx = NULL;
    size_t read = 0;
    esp_err_t result = i2s_new_channel(&channel, NULL, &rx);
    if (result == ESP_OK) {
        result = i2s_channel_init_std_mode(rx, &config);
    }
    if (result == ESP_OK) {
        result = i2s_channel_enable(rx);
    }
    if (result == ESP_OK) {
        result = i2s_channel_read(rx, pcm, sizeof(pcm), &read, 300);
        esp_err_t disabled = i2s_channel_disable(rx);
        if (result == ESP_OK) {
            result = disabled;
        }
    }
    if (rx != NULL) {
        i2s_del_channel(rx);
    }

    const unsigned frames = read / sizeof(pcm[0]);
    mic_features_t slots[2] = {0};
    const unsigned errors = inspect_microphone(pcm, frames, slots);
    printf("BOARD_I2S_DMA rc=%d frames=%u rate=%u mismatches=%u\n", result, frames, MIC_RATE, errors);
    printf("BOARD_I2S_FEATURES left_peak=%u right_peak=%u left_sum_squares=%" PRIu64
           " right_sum_squares=%" PRIu64 " left_full_scale=%u right_full_scale=%u\n",
           slots[0].peak, slots[1].peak, slots[0].sum_squares, slots[1].sum_squares,
           slots[0].full_scale, slots[1].full_scale);
    return result == ESP_OK && frames == MIC_TEST_FRAMES && errors == 0;
}

static bool timer_sleep(void) {
    esp_err_t result = esp_sleep_enable_timer_wakeup(TIMER_WAKE_US);
    if (result == ESP_OK) {
        result = esp_light_sleep_start();
    }
    const bool light_timer = esp_sleep_get_wakeup_cause() == ESP_SLEEP_WAKEUP_TIMER;
    printf("BOARD_LIGHT_TIMER rc=%d timer_wake=%d\n", result, light_timer);
    if (result != ESP_OK || !light_timer) {
        return false;
    }
    result = esp_sleep_enable_timer_wakeup(TIMER_WAKE_US);
    if (result != ESP_OK) {
        printf("BOARD_DEEP_START rc=%d\n", result);
        return false;
    }
    retained_marker = RTC_MARKER;
    fflush(stdout);
    esp_deep_sleep_start();
}

bool openmbot_emulated_board_resume(bool ulp_disarmed) {
    const bool deep_reset = esp_reset_reason() == ESP_RST_DEEPSLEEP;
    const bool retained = retained_marker == RTC_MARKER;
    if (!deep_reset && !retained) {
        return false;
    }
    retained_marker = 0;
    const bool timer = esp_sleep_get_wakeup_cause() == ESP_SLEEP_WAKEUP_TIMER;
    printf("BOARD_DEEP_TIMER timer_wake=%d deep_reset=%d retained=%d ulp_disarmed=%d\n",
           timer, deep_reset, retained, ulp_disarmed);
    printf("BOARD_DONE failures=%d\n", !(timer && deep_reset && retained && ulp_disarmed));
    return true;
}

bool openmbot_emulated_board_io(const i2s_std_gpio_config_t *mic) {
    uint8_t start = 0;
    esp_err_t result = wait_for_fixture(&start);
    if (result != ESP_OK || (start != 'I' && start != 'T')) {
        printf("BOARD_IO_START rc=%d command=%u\n", result, start);
        return false;
    }
    if (start == 'T') {
        return timer_sleep();
    }
    esp_err_t lcd = lcd_transfer();
    printf("BOARD_LCD_DMA rc=%d\n", lcd);
    return microphone_transfer(mic) && lcd == ESP_OK;
}
