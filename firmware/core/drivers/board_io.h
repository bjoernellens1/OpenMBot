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
// Speaker amplifier enable, 0x58 P1_3 active high (CyberPi onboard speaker, GPIO25 DAC path).
// Routed through the board I2C task like board_io_lcd_pins; the pin is a GPIO output that starts
// low and is driven low again on teardown. false when not ready or on a bus error.
bool board_io_amp(bool on);
// Input port registers 0x00/0x01 of 0x58 then 0x5B (bring-up probe); false when not ready or on a bus error.
bool board_io_expander_inputs(uint8_t out[4]);
board_io_health_t board_io_health(void);
// The shared I2C master bus (NULL until ready). The IMU task adds its device here.
void *board_io_bus(void);

// Hardware reset (docs/POWER.md "Full reset"): software-reset the AW9523B expanders (register 0x7F = 0) and
// reinitialise them (bit 0 = 0x58, bit 1 = 0x5B). The LCD pin outputs return to their last requested state.
// Blocks up to ~200 ms; false when not ready or on a bus error.
bool board_io_reset_expanders(uint8_t which_mask);
// Pulse the ST7789 RESET line (0x58 P1_5) low for 10 ms, then wait 125 ms for the controller.
bool board_io_lcd_reset(void);
// Peripheral power: false darkens the LED bar and refuses further LED writes (board_io_leds returns false)
// until it is true again; the last frame is shown again when re-enabled.
void board_io_leds_enable(bool on);
bool board_io_leds_enabled(void);
// Last value written to the 0x58 P1 output register (D/C bit4, RESET bit5, backlight bit7).
uint8_t board_io_lcd_state(void);
// CyberPi physical 8-button bitmask (AW9523B at 0x58, active low).
#define BOARD_BTN_LEFT   (1u << 0)  // 0x58 P0_0: joystick left
#define BOARD_BTN_UP     (1u << 1)  // 0x58 P0_1: joystick up
#define BOARD_BTN_RIGHT  (1u << 2)  // 0x58 P0_2: joystick right
#define BOARD_BTN_MID    (1u << 3)  // 0x58 P0_3: joystick center press
#define BOARD_BTN_DOWN   (1u << 4)  // 0x58 P0_4: joystick down
#define BOARD_BTN_B      (1u << 5)  // 0x58 P0_5: button B
#define BOARD_BTN_A      (1u << 6)  // 0x58 P0_6: button A
#define BOARD_BTN_HOME   (1u << 7)  // 0x58 P1_0: side home / menu button

// Power-switch search only: drive the unused expander pin 0x5B P1_7 low (0) / high (1), or return it to a high-impedance
// input (-1). No other expander pin can be reached through this call.
bool board_io_pin_probe(int level);
// Read debounced 8-button state and atomically consume sticky pressed/released edge bitmasks.
// Returns false before board_io is ready.
bool board_io_buttons_poll(uint8_t *held, uint8_t *pressed, uint8_t *released);
// While the on-device LCD menu is open, suppress raw A/B gamepad panel shortcuts so menu
// navigation never toggles Bluetooth accidentally. Restores immediately on close.
void board_io_set_panel_ui_active(bool active);
bool board_io_panel_ui_active(void);
