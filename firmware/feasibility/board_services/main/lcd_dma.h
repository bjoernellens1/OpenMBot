/* SPDX-License-Identifier: MIT */
#pragma once

#include "driver/i2c_master.h"
#include "driver/spi_master.h"
#include "lcd_rect.h"

enum {
    LCD_MOSI_GPIO = 2, LCD_CLOCK_GPIO = 4, LCD_CS_GPIO = 12,
    LCD_FONT_CS_GPIO = 27, LCD_EXPANDER_ADDR = 0x58, LCD_DC_BIT = 4,
};

typedef struct {
    spi_device_handle_t spi;
    i2c_master_dev_handle_t expander;
    uint8_t *staging;
} openmbot_lcd_dma_t;

/* Use these only when the caller owns SPI2. An existing owner can supply its own handle. */
esp_err_t openmbot_lcd_spi_open(spi_device_handle_t *spi);
esp_err_t openmbot_lcd_spi_close(spi_device_handle_t spi);

/* Zero-initialize the context. The caller owns the initialized panel and port 1. */
esp_err_t openmbot_lcd_dma_attach(openmbot_lcd_dma_t *lcd, spi_device_handle_t spi,
    i2c_master_dev_handle_t expander);
void openmbot_lcd_dma_detach(openmbot_lcd_dma_t *lcd);
esp_err_t openmbot_lcd_dma_redraw(openmbot_lcd_dma_t *lcd, openmbot_rect_t rect,
    const uint8_t *pixels, size_t count);
