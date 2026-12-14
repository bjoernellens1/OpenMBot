// CyberPi board I/O: owns the I2C bus (GPIO18 SCL / GPIO19 SDA) with the two AW9523B
// expanders (0x58 LED rail + LCD pins, 0x5B LED die sinks) and a software-PWM task for
// the LED bar. See docs/LED.md.
#pragma once

#include <stdbool.h>
#include <stdint.h>

#define BOARD_IO_LEDS 5
#define BOARD_IO_PLANES 4   // binary code modulation bit planes, durations 1,2,4,8 units
#define BOARD_IO_LEVELS 15  // duty 0..15 (all planes lit = full on)

typedef struct {
    uint32_t frame_hz;      // frames per second actually executed (0 while no PWM is needed)
    uint32_t i2c_errors;
    uint32_t max_slot_us;   // longest plane update (sink register writes) in the task
    uint32_t late;          // planes that were late (next alarm already past) or coalesced
    bool ready;
} board_io_health_t;

void board_io_start(void);  // creates the task; bus init happens inside it
bool board_io_ready(void);
// rgb: 15 bytes, R,G,B for LEDs 1..5. app=true is the application, false the status display.
// Returns false when not ready or when the other owner holds the LEDs.
bool board_io_leds(const uint8_t *rgb, bool app);
bool board_io_leds_off(bool app);
void board_io_set_owner_app(bool app);
bool board_io_owner_app(void);
void board_io_set_brightness(uint8_t percent);
uint8_t board_io_brightness(void);
// Applies to the 0x58 P1 output register (D/C bit4, RESET bit5, backlight bit7).
bool board_io_lcd_pins(uint8_t set_mask, uint8_t clear_mask);
// Input port registers 0x00/0x01 of 0x58 then 0x5B (bring-up probe); false when not ready or on a bus error.
bool board_io_expander_inputs(uint8_t out[4]);
board_io_health_t board_io_health(void);
// The shared I2C master bus (NULL until ready). The IMU task adds its device here.
void *board_io_bus(void);
