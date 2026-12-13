/* SPDX-License-Identifier: MIT */
#include "lcd_dma.h"

#include <string.h>
#include "esp_heap_caps.h"

enum { I2C_DEADLINE_MS = 20, EXP_ID = 0x10, EXP_GPIO_MODE = 0x13, EXP_CONF = 0x05, EXP_OUTPUT = 0x03 };

esp_err_t openmbot_lcd_spi_open(spi_device_handle_t *spi) {
    if (spi == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    const spi_bus_config_t bus = {
        .mosi_io_num = LCD_MOSI_GPIO, .miso_io_num = -1, .sclk_io_num = LCD_CLOCK_GPIO,
        .quadwp_io_num = -1, .quadhd_io_num = -1, .data4_io_num = -1, .data5_io_num = -1,
        .data6_io_num = -1, .data7_io_num = -1, .max_transfer_sz = LCD_DMA_BYTES,
    };
    const spi_device_interface_config_t panel = {
        .clock_speed_hz = 10000000, .mode = 0, .spics_io_num = LCD_CS_GPIO, .queue_size = 1,
    };
    esp_err_t result = spi_bus_initialize(SPI2_HOST, &bus, SPI_DMA_CH_AUTO);
    if (result != ESP_OK) {
        return result;
    }
    result = spi_bus_add_device(SPI2_HOST, &panel, spi);
    if (result != ESP_OK) {
        spi_bus_free(SPI2_HOST);
    }
    return result;
}

esp_err_t openmbot_lcd_spi_close(spi_device_handle_t spi) {
    esp_err_t result = spi_bus_remove_device(spi);
    return result == ESP_OK ? spi_bus_free(SPI2_HOST) : result;
}

static esp_err_t read_register(i2c_master_dev_handle_t expander, uint8_t reg, uint8_t *value) {
    return i2c_master_transmit_receive(expander, &reg, 1, value, 1, I2C_DEADLINE_MS);
}

esp_err_t openmbot_lcd_dma_attach(openmbot_lcd_dma_t *lcd, spi_device_handle_t spi,
        i2c_master_dev_handle_t expander) {
    if (lcd == NULL || spi == NULL || expander == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    if (lcd->staging != NULL) {
        return ESP_ERR_INVALID_STATE;
    }
    uint8_t id, direction, mode;
    esp_err_t result = read_register(expander, EXP_ID, &id);
    if (result == ESP_OK) {
        result = read_register(expander, EXP_CONF, &direction);
    }
    if (result == ESP_OK) {
        result = read_register(expander, EXP_GPIO_MODE, &mode);
    }
    if (result != ESP_OK) {
        return result;
    }
    if (id != 0x23 || (direction & (1U << LCD_DC_BIT)) || !(mode & (1U << LCD_DC_BIT))) {
        return ESP_ERR_INVALID_STATE;
    }

    uint8_t *staging = heap_caps_malloc(LCD_DMA_BYTES, MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL);
    if (staging == NULL) {
        return ESP_ERR_NO_MEM;
    }
    *lcd = (openmbot_lcd_dma_t){ .spi = spi, .expander = expander, .staging = staging };
    return ESP_OK;
}

void openmbot_lcd_dma_detach(openmbot_lcd_dma_t *lcd) {
    if (lcd != NULL) {
        heap_caps_free(lcd->staging);
        *lcd = (openmbot_lcd_dma_t){0};
    }
}

static int send(void *context, bool data, const uint8_t *bytes, size_t count) {
    openmbot_lcd_dma_t *lcd = context;
    const uint8_t mask = 1U << LCD_DC_BIT;
    uint8_t output;
    esp_err_t result = read_register(lcd->expander, EXP_OUTPUT, &output);
    if (result != ESP_OK) {
        return result;
    }
    uint8_t next = data ? output | mask : output & ~mask;
    if (next != output) {
        const uint8_t command[] = { EXP_OUTPUT, next };
        result = i2c_master_transmit(lcd->expander, command, sizeof(command), I2C_DEADLINE_MS);
        if (result != ESP_OK) {
            return result;
        }
    }
    spi_transaction_t transaction = { .length = count * 8 };
    if (count <= sizeof(transaction.tx_data)) {
        transaction.flags = SPI_TRANS_USE_TXDATA;
        memcpy(transaction.tx_data, bytes, count);
    } else {
        transaction.tx_buffer = bytes;
    }
    return spi_device_transmit(lcd->spi, &transaction);
}

esp_err_t openmbot_lcd_dma_redraw(openmbot_lcd_dma_t *lcd, openmbot_rect_t rect,
        const uint8_t *pixels, size_t count) {
    if (lcd == NULL || lcd->staging == NULL) {
        return ESP_ERR_INVALID_STATE;
    }
    int result = openmbot_lcd_redraw(rect, pixels, count, lcd->staging, send, lcd);
    return result == LCD_INVALID_RECTANGLE ? ESP_ERR_INVALID_ARG : result;
}
