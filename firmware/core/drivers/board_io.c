// CyberPi board I/O and LED hardware dimming. Design notes (also docs/LED.md):
//  - The LED cathodes are on the 0x5B sink chip. In LED mode (register 0x12 for P0 / 0x13 for
//    P1; bit = 0 means LED mode) a pin is a constant-current sink and the LED brightness is the
//    pin's DIM register, 0..255: smooth, flicker-free, 256 levels (measured on the robot
//    2026-12-14, P0_3 with DIM register 0x27). The old software PWM is gone.
//  - The DIM mapping is not linear: DIM0..DIM3 (0x20..0x23) = P1_0..P1_3, DIM4..DIM11
//    (0x24..0x2B) = P0_0..P0_7, DIM12..DIM15 (0x2C..0x2F) = P1_4..P1_7. Channel 15 (P1_7) is
//    unused and never enters LED mode.
//  - The dim task is the only code touching the I2C bus after init. It waits for a notification,
//    adopts the newest published brightness table under a spinlock and writes only the DIM
//    registers whose value changed (one 2-byte transaction each), then applies any pending 0x58
//    P1 (LCD) request. There is no mutex shared with the task: leds()/brightness publish a
//    prepared table under a spinlock; lcd_pins() publishes a target and waits (bounded) for the
//    task to apply it.
//  - Task priority 4: below acquisition (5) and control (6).
#include "board_io.h"
#include "drivers.h"
#if OPENMBOT_GAMEPAD
#include "gamepad.h"
#include "gamepad_logic.h"
#endif

#include <string.h>

#include "driver/i2c_master.h"
#ifdef CONFIG_PM_ENABLE
#include "esp_pm.h"
#endif
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/idf_additions.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

#define BOARD_IO_TASK_PRIORITY 4
#define BOARD_IO_CORE 1  // keep off CPU0 (control + acquisition)
#define BOARD_IO_STACK_BYTES 6144
#define SDA_GPIO 19
#define SCL_GPIO 18
#define I2C_HZ 400000
#define I2C_TIMEOUT_MS 10
#define LCD_WAIT_MS 100
#define STATS_WINDOW_US 1000000
#define LED_CHANNELS 15  // channels 0..14 of 0x5B; channel 15 (P1_7) is unused

#define AW_SOFT_RESET_REG 0x7Fu  // AW9523B: writing 0x00 resets every register
#define ADDR_RAIL 0x58
#define ADDR_SINK 0x5B
#define LCD_MASK ((1 << 4) | (1 << 5) | (1 << 7))
#define AMP_MASK (1 << 3)      // 0x58 P1_3: speaker amplifier enable, active high (board pin fact)
#define LED_MODE_MASK 0x7FFFu  // channels 0..14 go to LED mode; channel 15 stays in GPIO mode
// 0x58 LED channels exclude the LCD, speaker amp, and CyberPi 8-button GPIO pins:
// P0_0..P0_6 = joystick (L/U/R/MID/D) + B + A; P1_0 = Home/Menu (all active low).
#define RAIL_GPIO_MASK (LCD_MASK | AMP_MASK)
#define RAIL_P0_BUTTONS 0x7Fu      // P0_0..P0_6: LEFT, UP, RIGHT, MID, DOWN, B, A
#define RAIL_P1_BUTTON_HOME 0x01u  // P1_0: HOME / MENU
#define RAIL_BUTTON_A (1u << 6)
#define RAIL_BUTTON_B (1u << 5)
#define BUTTON_POLL_MS 40          // 25 Hz on CPU1: <=40 ms button latency, <120 us I2C per poll
#define BOARD_WAIT_MS BUTTON_POLL_MS
#define RAIL_MASK (0xFFFFu & ~(((RAIL_GPIO_MASK | RAIL_P1_BUTTON_HOME) << 8) | RAIL_P0_BUTTONS))

// (R, G, B) sink channels of LED1..LED5 (matches status_display._DIE); channel n = P0_n, n<8, else P1_(n-8).
static const uint8_t die[BOARD_IO_LEDS][3] = {
    {8, 9, 10}, {11, 0, 1}, {2, 3, 4}, {5, 6, 7}, {12, 13, 14},  // camera-verified; channel 15 unused
};
static const uint8_t rail_dim[] = {0x21, 0x22, 0x2B, 0x2E};

static i2c_master_bus_handle_t bus;
static i2c_master_dev_handle_t dev_rail, dev_sink;
static SemaphoreHandle_t api_lock;  // serialises API callers only; the task never takes it
static StaticSemaphore_t api_lock_storage;
static SemaphoreHandle_t lcd_done;
static StaticSemaphore_t lcd_done_storage;
static SemaphoreHandle_t inputs_done;
static StaticSemaphore_t inputs_done_storage;
static StaticTask_t task_storage;
static StackType_t task_stack[BOARD_IO_STACK_BYTES / sizeof(StackType_t)];
static TaskHandle_t task;
static portMUX_TYPE pending_lock = portMUX_INITIALIZER_UNLOCKED;

// Published by API callers under pending_lock, adopted by the task.
static uint8_t pending_dim[LED_CHANNELS];
static bool pending_valid;
static uint8_t lcd_target;
// Input port read request (bring-up probe): the task fills inputs_value for 0x58 P0/P1, 0x5B P0/P1.
static volatile bool inputs_request;
static uint8_t inputs_value[4];
static volatile bool inputs_ok;

static volatile bool is_ready;
static SemaphoreHandle_t reset_done;
static StaticSemaphore_t reset_done_storage;
static volatile bool reset_request;
static volatile bool reset_ok;
static volatile uint8_t reset_mask;
static SemaphoreHandle_t probe_done;
static StaticSemaphore_t probe_done_storage;
static volatile bool probe_request;
static volatile bool probe_ok;
static volatile int8_t probe_level;  // 0 / 1 drive 0x5B P1_7, -1 back to an input
static volatile bool leds_on = true;  // peripheral power API: false keeps the bar dark
static volatile uint8_t lcd_applied;  // task-owned shadow of 0x58 P1 output
// Debounced 8-button state + sticky edges protected by pending_lock (zero-wait read from Python).
static uint8_t btn_held;
static uint8_t btn_pressed_edges;
static uint8_t btn_released_edges;
static volatile bool panel_ui_active;
static bool owner_app;
static uint8_t brightness = 100;
static uint8_t last_rgb[BOARD_IO_LEDS * 3];
static bool have_rgb;

static volatile uint32_t stat_dim_writes, stat_errors, stat_max_slot_us;
static uint32_t stat_frame_hz;

static esp_err_t write_regs(i2c_master_dev_handle_t dev, uint8_t reg, const uint8_t *data, size_t length) {
    uint8_t frame[3];
    frame[0] = reg;
    memcpy(frame + 1, data, length);
    return i2c_master_transmit(dev, frame, length + 1, I2C_TIMEOUT_MS);
}

static esp_err_t write_reg(i2c_master_dev_handle_t dev, uint8_t reg, uint8_t value) {
    esp_err_t error = write_regs(dev, reg, &value, 1);
    return error == ESP_OK ? error : write_regs(dev, reg, &value, 1);  // one retry
}

static esp_err_t read_reg(i2c_master_dev_handle_t dev, uint8_t reg, uint8_t *value) {
    esp_err_t error = i2c_master_transmit_receive(dev, &reg, 1, value, 1, I2C_TIMEOUT_MS);
    return error == ESP_OK ? error : i2c_master_transmit_receive(dev, &reg, 1, value, 1, I2C_TIMEOUT_MS);
}

static esp_err_t rmw(i2c_master_dev_handle_t dev, uint8_t reg, uint8_t mask, bool set) {
    uint8_t value;
    esp_err_t error = read_reg(dev, reg, &value);
    if (error != ESP_OK) {
        return error;
    }
    value = set ? (value | mask) : (value & ~mask);
    return write_reg(dev, reg, value);
}

// DIM register of channel n (P0_n for n<8, P1_(n-8) otherwise); the AW9523B mapping is not linear.
static uint8_t dim_reg(uint8_t channel) {
    if (channel < 8) {
        return (uint8_t)(0x24 + channel);  // P0_0..P0_7
    }
    if (channel < 12) {
        return (uint8_t)(0x20 + (channel - 8));  // P1_0..P1_3
    }
    return (uint8_t)(0x2C + (channel - 12));  // P1_4..P1_6 (P1_7, channel 15, is unused)
}

static esp_err_t configure_regs(bool use_preset, uint8_t preset);

static esp_err_t configure(void) {
    i2c_master_bus_config_t config = {
        .i2c_port = I2C_NUM_0,
        .sda_io_num = SDA_GPIO,
        .scl_io_num = SCL_GPIO,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true,
    };
    esp_err_t error = i2c_new_master_bus(&config, &bus);
    if (error != ESP_OK) {
        return error;
    }
    i2c_device_config_t device = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = ADDR_RAIL,
        .scl_speed_hz = I2C_HZ,
    };
    if ((error = i2c_master_bus_add_device(bus, &device, &dev_rail)) != ESP_OK) {
        return error;
    }
    device.device_address = ADDR_SINK;
    if ((error = i2c_master_bus_add_device(bus, &device, &dev_sink)) != ESP_OK) {
        return error;
    }
    return configure_regs(false, 0);
}

// Register setup of both expanders. `preset` (use_preset) is written to the 0x58 P1 output register before
// the LCD pins become outputs, so a reset does not glitch RESET / backlight; otherwise the register is read back.
static esp_err_t configure_regs(bool use_preset, uint8_t preset) {
    esp_err_t error;
    // 0x5B LED channels: LED mode on channels 0..14 (bit 0 = LED mode, constant-current sink).
    // Channel 15 (P1_7) is unused and keeps its GPIO-mode bit. DIM 0 -> all LEDs off.
    if ((error = rmw(dev_sink, 0x12, LED_MODE_MASK & 0xFF, false)) != ESP_OK
        || (error = rmw(dev_sink, 0x13, LED_MODE_MASK >> 8, false)) != ESP_OK
        || (error = write_reg(dev_sink, 0x11, 0x10)) != ESP_OK) {
        return error;
    }
    for (uint8_t ch = 0; ch < LED_CHANNELS; ++ch) {
        if ((error = write_reg(dev_sink, dim_reg(ch), 0)) != ESP_OK) {
            return error;
        }
    }
    // 0x58 rail: LED mode only on the non-LCD channels, full DIM.
    const uint16_t rail = (uint16_t)RAIL_MASK;
    if ((error = rmw(dev_rail, 0x11, 0x03, false)) != ESP_OK
        || (error = rmw(dev_rail, 0x12, rail & 0xFF, false)) != ESP_OK
        || (error = rmw(dev_rail, 0x13, rail >> 8, false)) != ESP_OK) {
        return error;
    }
    // Configure CyberPi 8 buttons as GPIO inputs (0x58 P0_0..P0_6 and P1_0, active low).
    if ((error = rmw(dev_rail, 0x04, RAIL_P0_BUTTONS, true)) != ESP_OK
        || (error = rmw(dev_rail, 0x12, RAIL_P0_BUTTONS, true)) != ESP_OK
        || (error = rmw(dev_rail, 0x05, RAIL_P1_BUTTON_HOME, true)) != ESP_OK
        || (error = rmw(dev_rail, 0x13, RAIL_P1_BUTTON_HOME, true)) != ESP_OK) {
        return error;
    }
    for (size_t i = 0; i < sizeof(rail_dim); ++i) {
        if ((error = write_reg(dev_rail, rail_dim[i], 0xFF)) != ESP_OK) {
            return error;
        }
    }
    // 0x58 LCD pins (P1_4 D/C, P1_5 RESET, P1_7 backlight) and the speaker amp enable (P1_3):
    // GPIO outputs, state kept in the same output-register shadow. First configuration forces the
    // amp bit low so the amplifier stays muted until audio asks for it.
    uint8_t out = preset;
    if (!use_preset) {
        if ((error = read_reg(dev_rail, 0x03, &out)) != ESP_OK) {
            return error;
        }
        out &= ~AMP_MASK;
    }
    if ((error = write_reg(dev_rail, 0x03, out)) != ESP_OK
        || (error = rmw(dev_rail, 0x05, RAIL_GPIO_MASK, false)) != ESP_OK
        || (error = rmw(dev_rail, 0x13, RAIL_GPIO_MASK, true)) != ESP_OK) {
        return error;
    }
    lcd_applied = out;
    lcd_target = out;
    return ESP_OK;
}

// Dim task loop: no allocation, no formatting, no floating point, no lock shared with callers.
static void dim_task(void *arg) {
    (void)arg;
#ifdef CONFIG_PM_ENABLE
    // The automatic light sleep stops the APB clock and breaks I2C mid-transfer: hold this
    // lock for each batch of writes/reads below (one acquire/release pair per batch).
    esp_pm_lock_handle_t pm_lock;
    esp_pm_lock_create(ESP_PM_NO_LIGHT_SLEEP, 0, "board_io", &pm_lock);
#endif
    uint8_t shadow[LED_CHANNELS];  // DIM registers as last written (init wrote 0)
    for (size_t i = 0; i < LED_CHANNELS; ++i) {
        shadow[i] = 0;
    }
    uint32_t window_writes = 0;
    int64_t window_start = esp_timer_get_time();
    int64_t next_buttons_us = window_start;
    uint8_t prev_raw_btn = 0;
    uint8_t debounced_btn = 0;
    bool btn_primed = false;
    for (;;) {
        ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(BOARD_WAIT_MS));
        bool adopt;
        uint8_t values[LED_CHANNELS];
        uint8_t lcd;
        portENTER_CRITICAL(&pending_lock);
        adopt = pending_valid;
        if (adopt) {
            for (size_t i = 0; i < LED_CHANNELS; ++i) {
                values[i] = pending_dim[i];
            }
            pending_valid = false;
        }
        lcd = lcd_target;
        portEXIT_CRITICAL(&pending_lock);
        int64_t start = esp_timer_get_time();
        if (adopt) {
#ifdef CONFIG_PM_ENABLE
            esp_pm_lock_acquire(pm_lock);
#endif
            for (size_t ch = 0; ch < LED_CHANNELS; ++ch) {
                if (values[ch] != shadow[ch]) {
                    if (write_reg(dev_sink, dim_reg((uint8_t)ch), values[ch]) == ESP_OK) {
                        shadow[ch] = values[ch];
                        ++stat_dim_writes;
                    } else {
                        ++stat_errors;
                        shadow[ch] = (uint8_t)~values[ch];  // force a rewrite
                    }
                }
            }
#ifdef CONFIG_PM_ENABLE
            esp_pm_lock_release(pm_lock);
#endif
        }
        uint32_t took = (uint32_t)(esp_timer_get_time() - start);
        if (took > stat_max_slot_us) {
            stat_max_slot_us = took;
        }
        if (lcd != lcd_applied) {
#ifdef CONFIG_PM_ENABLE
            esp_pm_lock_acquire(pm_lock);
#endif
            if (write_reg(dev_rail, 0x03, lcd) == ESP_OK) {
                lcd_applied = lcd;
            } else {
                ++stat_errors;
            }
#ifdef CONFIG_PM_ENABLE
            esp_pm_lock_release(pm_lock);
#endif
            xSemaphoreGive(lcd_done);
        }
        if (reset_request) {
#ifdef CONFIG_PM_ENABLE
            esp_pm_lock_acquire(pm_lock);
#endif
            // AW9523B software reset: register 0x7F <- 0x00 returns every register to its default.
            bool ok = true;
            if ((reset_mask & 1) && write_reg(dev_rail, AW_SOFT_RESET_REG, 0x00) != ESP_OK) {
                ok = false;
            }
            if ((reset_mask & 2) && write_reg(dev_sink, AW_SOFT_RESET_REG, 0x00) != ESP_OK) {
                ok = false;
            }
            vTaskDelay(pdMS_TO_TICKS(5));
            uint8_t keep;
            portENTER_CRITICAL(&pending_lock);
            keep = lcd_target;
            portEXIT_CRITICAL(&pending_lock);
            ok = ok && configure_regs(true, keep) == ESP_OK;
            for (size_t i = 0; i < LED_CHANNELS; ++i) {
                shadow[i] = 0;  // configure_regs wrote DIM 0 on every channel
            }
            if (ok) {
                lcd_applied = keep;
            } else {
                ++stat_errors;
            }
#ifdef CONFIG_PM_ENABLE
            esp_pm_lock_release(pm_lock);
#endif
            reset_ok = ok;
            reset_request = false;
            xSemaphoreGive(reset_done);
        }
        if (probe_request) {
            // Power-switch search (scripts/peripheral_probe.py): 0x5B P1_7 is the only unused expander pin.
            bool ok;
            if (probe_level < 0) {
                ok = rmw(dev_sink, 0x05, 0x80, true) == ESP_OK;  // input again (high impedance)
            } else {
                ok = rmw(dev_sink, 0x13, 0x80, true) == ESP_OK    // GPIO mode
                    && rmw(dev_sink, 0x03, 0x80, probe_level != 0) == ESP_OK
                    && rmw(dev_sink, 0x05, 0x80, false) == ESP_OK;  // output
            }
            probe_ok = ok;
            probe_request = false;
            xSemaphoreGive(probe_done);
        }
        if (inputs_request) {
#ifdef CONFIG_PM_ENABLE
            esp_pm_lock_acquire(pm_lock);
#endif
            bool ok = read_reg(dev_rail, 0x00, &inputs_value[0]) == ESP_OK
                && read_reg(dev_rail, 0x01, &inputs_value[1]) == ESP_OK
                && read_reg(dev_sink, 0x00, &inputs_value[2]) == ESP_OK
                && read_reg(dev_sink, 0x01, &inputs_value[3]) == ESP_OK;
#ifdef CONFIG_PM_ENABLE
            esp_pm_lock_release(pm_lock);
#endif
            if (!ok) {
                ++stat_errors;
            }
            inputs_ok = ok;
            inputs_request = false;
            xSemaphoreGive(inputs_done);
        }
        int64_t now = esp_timer_get_time();
        if (now >= next_buttons_us) {
            next_buttons_us = now + BUTTON_POLL_MS * 1000;
            uint8_t p0 = UINT8_MAX, p1 = UINT8_MAX;
            #ifdef CONFIG_PM_ENABLE
            esp_pm_lock_acquire(pm_lock);
            #endif
            bool valid = read_reg(dev_rail, 0x00, &p0) == ESP_OK
                && read_reg(dev_rail, 0x01, &p1) == ESP_OK;
            #ifdef CONFIG_PM_ENABLE
            esp_pm_lock_release(pm_lock);
            #endif
            if (valid) {
                // Active-low inputs mapped 1:1 to BOARD_BTN_* bitmask.
                uint8_t raw = (uint8_t)((~p0) & RAIL_P0_BUTTONS);
                if (!(p1 & RAIL_P1_BUTTON_HOME)) {
                    raw |= BOARD_BTN_HOME;
                }
                if (!btn_primed) {
                    prev_raw_btn = raw;
                    debounced_btn = raw;
                    btn_primed = true;
                    portENTER_CRITICAL(&pending_lock);
                    btn_held = raw;
                    portEXIT_CRITICAL(&pending_lock);
                } else {
                    // Per-bit 2-sample debounce so simultaneous stick + button presses never block each other.
                    uint8_t stable = (uint8_t)(~(raw ^ prev_raw_btn));
                    uint8_t next = (uint8_t)((debounced_btn & ~stable) | (raw & stable));
                    prev_raw_btn = raw;
                    if (next != debounced_btn) {
                        uint8_t changed = (uint8_t)(next ^ debounced_btn);
                        uint8_t pressed = (uint8_t)(changed & next);
                        uint8_t released = (uint8_t)(changed & debounced_btn);
                        debounced_btn = next;
                        portENTER_CRITICAL(&pending_lock);
                        btn_held = debounced_btn;
                        btn_pressed_edges |= pressed;
                        btn_released_edges |= released;
                        portEXIT_CRITICAL(&pending_lock);
                    }
                }
            }
            #if OPENMBOT_GAMEPAD
            // Preserve native A/B gamepad shortcuts while menu is closed; pause while on-device UI owns A/B.
            uint8_t gp_buttons = ((p0 & RAIL_BUTTON_A) ? 0 : GP_PANEL_A)
                | ((p0 & RAIL_BUTTON_B) ? 0 : GP_PANEL_B);
            openmbot_gamepad_panel(valid && !panel_ui_active, gp_buttons, (uint32_t)(now / 1000));
            #endif
        }
        if (now - window_start >= STATS_WINDOW_US) {
            stat_frame_hz = (uint32_t)((uint64_t)(stat_dim_writes - window_writes) * 1000000u
                / (uint64_t)(now - window_start));
            window_writes = stat_dim_writes;
            window_start = now;
        }
    }
}

static void init_task(void *arg) {
    if (configure() != ESP_OK) {
        ++stat_errors;
        vTaskSuspend(NULL);
    }
    is_ready = true;
    dim_task(arg);
}

void board_io_start(void) {
    api_lock = xSemaphoreCreateMutexStatic(&api_lock_storage);
    lcd_done = xSemaphoreCreateBinaryStatic(&lcd_done_storage);
    inputs_done = xSemaphoreCreateBinaryStatic(&inputs_done_storage);
    reset_done = xSemaphoreCreateBinaryStatic(&reset_done_storage);
    probe_done = xSemaphoreCreateBinaryStatic(&probe_done_storage);
    for (size_t i = 0; i < LED_CHANNELS; ++i) {
        pending_dim[i] = 0;
    }
    task = xTaskCreateStaticPinnedToCore(init_task, "board_io", sizeof(task_stack), NULL,
        BOARD_IO_TASK_PRIORITY, task_stack, &task_storage, BOARD_IO_CORE);
}

bool board_io_ready(void) {
    return is_ready;
}

// 8-bit gamma (v^2, rounded) then global brightness scaling; any non-zero input gives at least 1.
static uint8_t dim_of(uint8_t value, uint8_t percent) {
    if (value == 0) {
        return 0;
    }
    uint32_t out = ((uint32_t)value * value + 127) / 255;
    out = (out * percent + 50) / 100;
    return out ? (uint8_t)out : 1;
}

// Caller holds api_lock. Builds the brightness table and publishes it for the task.
static void publish_locked(const uint8_t *rgb) {
    uint8_t table[LED_CHANNELS];
    for (size_t led = 0; led < BOARD_IO_LEDS; ++led) {
        for (size_t colour = 0; colour < 3; ++colour) {
            table[die[led][colour]] = leds_on ? dim_of(rgb[led * 3 + colour], brightness) : 0;
        }
    }
    portENTER_CRITICAL(&pending_lock);
    memcpy(pending_dim, table, sizeof(table));
    pending_valid = true;
    portEXIT_CRITICAL(&pending_lock);
    xTaskNotifyGive(task);
}

static bool leds_locked(const uint8_t *rgb, bool app) {
    if (!is_ready || app != owner_app) {
        return false;
    }
    xSemaphoreTake(api_lock, portMAX_DELAY);
    memcpy(last_rgb, rgb, sizeof(last_rgb));
    have_rgb = true;
    publish_locked(last_rgb);
    xSemaphoreGive(api_lock);
    return true;
}

bool board_io_leds(const uint8_t *rgb, bool app) {
    return leds_locked(rgb, app);
}

bool board_io_leds_off(bool app) {
    static const uint8_t dark[BOARD_IO_LEDS * 3];
    return leds_locked(dark, app);
}

void board_io_set_owner_app(bool app) {
    owner_app = app;
}

bool board_io_owner_app(void) {
    return owner_app;
}

void board_io_set_brightness(uint8_t percent) {
    if (percent > 100) {
        percent = 100;
    }
    if (!is_ready) {
        brightness = percent;
        return;
    }
    xSemaphoreTake(api_lock, portMAX_DELAY);
    brightness = percent;
    if (have_rgb) {
        publish_locked(last_rgb);
    }
    xSemaphoreGive(api_lock);
}

uint8_t board_io_brightness(void) {
    return brightness;
}

// Caller holds no lock. Publishes the requested 0x58 P1 bits and waits (bounded) for the task.
static bool rail_pins_applied(uint8_t set_mask, uint8_t clear_mask) {
    xSemaphoreTake(api_lock, portMAX_DELAY);
    uint8_t want;
    portENTER_CRITICAL(&pending_lock);
    want = (uint8_t)((lcd_target | set_mask) & ~clear_mask);
    lcd_target = want;
    portEXIT_CRITICAL(&pending_lock);
    bool ok = true;
    if (want != lcd_applied) {
        xSemaphoreTake(lcd_done, 0);
        xTaskNotifyGive(task);
        ok = xSemaphoreTake(lcd_done, pdMS_TO_TICKS(LCD_WAIT_MS)) == pdTRUE && lcd_applied == want;
    }
    xSemaphoreGive(api_lock);
    return ok;
}

// Waits (bounded) until the task has written 0x58 P1; D/C must be on the bus before SPI data.
bool board_io_lcd_pins(uint8_t set_mask, uint8_t clear_mask) {
    if (!is_ready) {
        return false;
    }
    bool ok = rail_pins_applied(set_mask, clear_mask);
    if (ok) {
        drivers_note_ok(DRV_LCD_PINS, esp_timer_get_time());
    } else {
        drivers_note_error(DRV_LCD_PINS);
    }
    return ok;
}

// Speaker amplifier enable (0x58 P1_3, active high) through the same I2C task; the bit rides along
// in the P1 output register and never disturbs the LCD pins.
bool board_io_amp(bool on) {
    if (!is_ready) {
        return false;
    }
    return rail_pins_applied(on ? AMP_MASK : 0, on ? 0 : AMP_MASK);
}

// Reads the AW9523B input port registers (0x00 P0, 0x01 P1) of 0x58 and 0x5B through the task; no pin
// configuration is changed. out = {p0_58, p1_58, p0_5b, p1_5b}. Bounded wait.
bool board_io_expander_inputs(uint8_t out[4]) {
    if (!is_ready) {
        return false;
    }
    xSemaphoreTake(api_lock, portMAX_DELAY);
    xSemaphoreTake(inputs_done, 0);
    inputs_ok = false;
    inputs_request = true;
    xTaskNotifyGive(task);
    bool ok = xSemaphoreTake(inputs_done, pdMS_TO_TICKS(LCD_WAIT_MS)) == pdTRUE && inputs_ok;
    if (ok) {
        memcpy(out, inputs_value, sizeof(inputs_value));
    }
    xSemaphoreGive(api_lock);
    return ok;
}

void *board_io_bus(void) {
    return is_ready ? (void *)bus : NULL;
}

board_io_health_t board_io_health(void) {
    board_io_health_t health = {
        .frame_hz = stat_frame_hz,  // DIM register writes per second
        .i2c_errors = stat_errors,
        .max_slot_us = stat_max_slot_us,  // longest DIM write batch in the task
        .late = 0,  // hardware dimming: no bit planes, no late writes
        .ready = is_ready,
    };
    return health;
}
bool board_io_reset_expanders(uint8_t which_mask) {
    if (!is_ready) {
        return false;
    }
    xSemaphoreTake(api_lock, portMAX_DELAY);
    xSemaphoreTake(reset_done, 0);
    reset_ok = false;
    reset_mask = which_mask;
    reset_request = true;
    xTaskNotifyGive(task);
    bool ok = xSemaphoreTake(reset_done, pdMS_TO_TICKS(500)) == pdTRUE && reset_ok;
    if (have_rgb) {
        publish_locked(last_rgb);  // the DIM registers were cleared by the reset
    }
    xSemaphoreGive(api_lock);
    return ok;
}

bool board_io_lcd_reset(void) {
    const uint8_t reset_pin = 1 << 5;
    bool ok = board_io_lcd_pins(0, reset_pin);
    vTaskDelay(pdMS_TO_TICKS(10));
    ok = board_io_lcd_pins(reset_pin, 0) && ok;
    vTaskDelay(pdMS_TO_TICKS(125));
    return ok;
}

void board_io_leds_enable(bool on) {
    static const uint8_t dark[BOARD_IO_LEDS * 3];
    if (!is_ready) {
        leds_on = on;
        return;
    }
    xSemaphoreTake(api_lock, portMAX_DELAY);
    leds_on = on;
    publish_locked(have_rgb ? last_rgb : dark);
    xSemaphoreGive(api_lock);
}

bool board_io_leds_enabled(void) {
    return leds_on;
}

uint8_t board_io_lcd_state(void) {
    return lcd_applied;
}

bool board_io_pin_probe(int level) {
    if (!is_ready) {
        return false;
    }
    xSemaphoreTake(api_lock, portMAX_DELAY);
    xSemaphoreTake(probe_done, 0);
    probe_ok = false;
    probe_level = level < 0 ? -1 : level != 0;
    probe_request = true;
    xTaskNotifyGive(task);
    bool ok = xSemaphoreTake(probe_done, pdMS_TO_TICKS(200)) == pdTRUE && probe_ok;
    xSemaphoreGive(api_lock);
    return ok;
}

bool board_io_buttons_poll(uint8_t *held, uint8_t *pressed, uint8_t *released) {
    if (!is_ready) {
        return false;
    }
    portENTER_CRITICAL(&pending_lock);
    uint8_t h = btn_held;
    uint8_t p = btn_pressed_edges;
    uint8_t r = btn_released_edges;
    btn_pressed_edges = 0;
    btn_released_edges = 0;
    portEXIT_CRITICAL(&pending_lock);
    if (held) {
        *held = h;
    }
    if (pressed) {
        *pressed = p;
    }
    if (released) {
        *released = r;
    }
    return true;
}

void board_io_set_panel_ui_active(bool active) {
    panel_ui_active = active;
}

bool board_io_panel_ui_active(void) {
    return panel_ui_active;
}
