idf_component_register(
    SRCS "main.c" "lcd_rect.c" "lcd_dma.c" "himem_probe.c"
    INCLUDE_DIRS "."
    REQUIRES ulp esp_adc esp_psram esp_driver_gpio esp_driver_i2c esp_driver_spi esp_driver_i2s
)
ulp_embed_binary(ulp_ambient_wake "ulp/ambient_wake.S" "main.c")
# Keep the board-side DMA entry point in the compile-only image for inspection.
target_link_options(${COMPONENT_LIB} INTERFACE "-Wl,--undefined=openmbot_lcd_dma_attach")
target_link_options(${COMPONENT_LIB} INTERFACE "-Wl,--undefined=openmbot_lcd_dma_redraw")
target_link_options(${COMPONENT_LIB} INTERFACE "-Wl,--undefined=openmbot_lcd_dma_detach")
target_link_options(${COMPONENT_LIB} INTERFACE "-Wl,--undefined=openmbot_lcd_spi_open")
target_link_options(${COMPONENT_LIB} INTERFACE "-Wl,--undefined=openmbot_lcd_spi_close")
