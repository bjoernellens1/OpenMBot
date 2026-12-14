// CyberPi board I/O and LED PWM. Design notes (also docs/LED.md):
//  - FreeRTOS tick is 100 Hz here, so slots are paced by a 1 MHz GPTimer alarm (ISR only
//    counts and notifies the task). The task always writes the word of the *current*
//    slot (state, not a queue), so a late wake skips slots instead of drifting the frame.
//  - 16 slots x 125 us = 2 ms frame (500 Hz nominal). A sink-word update is one 3-byte
//    I2C write (reg 0x02, P0, P1; AW9523B auto-increments) and is skipped when the word
//    did not change. Achieved rate is reported by board_io_health().
//  - Task priority 4: below acquisition (5) and control (6), CPU0.
#include "board_io.h"

#include <string.h>

#include "driver/gptimer.h"
#include "driver/i2c_master.h"
#include "esp_attr.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/idf_additions.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

#define BOARD_IO_TASK_PRIORITY 4
#define BOARD_IO_CORE 0
#define BOARD_IO_STACK_BYTES 6144
#define SDA_GPIO 19
#define SCL_GPIO 18
#define I2C_HZ 400000
#define I2C_TIMEOUT_MS 10
#define SLOT_US 125
#define STATS_WINDOW_US 1000000

#define ADDR_RAIL 0x58
#define ADDR_SINK 0x5B
#define LCD_MASK ((1 << 4) | (1 << 5) | (1 << 7))
#define SINK_MASK 0xFEFFu  // channel 8 unused
#define RAIL_MASK (0xFFFFu & ~((1u << 12) | (1u << 13) | (1u << 15)))
#define ALL_HIGH 0xFFFFu
#define NO_WORD 0x10000u

// (R, G, B) sink channels of LED1..LED5 (matches status_display._DIE).
static const uint8_t die[BOARD_IO_LEDS][3] = {
    {9, 11, 10}, {12, 0, 1}, {2, 3, 4}, {5, 6, 7}, {13, 15, 14},
};
static const uint8_t rail_dim[] = {0x20, 0x21, 0x22, 0x23, 0x24, 0x25, 0x26, 0x27, 0x28, 0x29, 0x2A, 0x2B, 0x2E};

static i2c_master_bus_handle_t bus;
static i2c_master_dev_handle_t dev_rail, dev_sink;
static SemaphoreHandle_t lock;  // bus and configuration
static StaticSemaphore_t lock_storage;
static StaticTask_t task_storage;
static StackType_t task_stack[BOARD_IO_STACK_BYTES / sizeof(StackType_t)];
static TaskHandle_t task;
static gptimer_handle_t timer;
static portMUX_TYPE table_lock = portMUX_INITIALIZER_UNLOCKED;

static volatile uint16_t words[BOARD_IO_LEVELS];  // sink word per slot
static volatile uint32_t slot_counter;            // advanced by the timer ISR
static volatile bool timer_running;
static volatile bool is_ready;
static bool owner_app;
static uint8_t brightness = 100;
static uint8_t last_rgb[BOARD_IO_LEDS * 3];
static bool have_rgb;
static uint8_t lcd_out;

static volatile uint32_t stat_frame_hz, stat_errors, stat_max_slot_us;

static esp_err_t write_regs(i2c_master_dev_handle_t dev, uint8_t reg, const uint8_t *data, size_t length) {
    uint8_t frame[3];
    frame[0] = reg;
    memcpy(frame + 1, data, length);
    return i2c_master_transmit(dev, frame, length + 1, I2C_TIMEOUT_MS);
}

static esp_err_t write_reg(i2c_master_dev_handle_t dev, uint8_t reg, uint8_t value) {
    return write_regs(dev, reg, &value, 1);
}

static esp_err_t read_reg(i2c_master_dev_handle_t dev, uint8_t reg, uint8_t *value) {
    return i2c_master_transmit_receive(dev, &reg, 1, value, 1, I2C_TIMEOUT_MS);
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

static esp_err_t write_sink(uint16_t word) {
    uint8_t data[2] = {word & 0xFF, word >> 8};
    return write_regs(dev_sink, 0x02, data, 2);  // 0x02/0x03 in one auto-incrementing write
}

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
    // 0x5B die sinks: GPIO mode, push-pull, outputs, all high (dark).
    if ((error = rmw(dev_sink, 0x12, SINK_MASK & 0xFF, true)) != ESP_OK
        || (error = rmw(dev_sink, 0x13, SINK_MASK >> 8, true)) != ESP_OK
        || (error = write_reg(dev_sink, 0x11, 0x10)) != ESP_OK
        || (error = rmw(dev_sink, 0x04, SINK_MASK & 0xFF, false)) != ESP_OK
        || (error = rmw(dev_sink, 0x05, SINK_MASK >> 8, false)) != ESP_OK
        || (error = write_sink(ALL_HIGH)) != ESP_OK) {
        return error;
    }
    // 0x58 rail: LED mode only on the non-LCD channels, full DIM.
    const uint16_t rail = (uint16_t)(RAIL_MASK);
    if ((error = rmw(dev_rail, 0x11, 0x03, false)) != ESP_OK
        || (error = rmw(dev_rail, 0x12, rail & 0xFF, false)) != ESP_OK
        || (error = rmw(dev_rail, 0x13, rail >> 8, false)) != ESP_OK) {
        return error;
    }
    for (size_t i = 0; i < sizeof(rail_dim); ++i) {
        if ((error = write_reg(dev_rail, rail_dim[i], 0xFF)) != ESP_OK) {
            return error;
        }
    }
    // 0x58 LCD pins (P1_4 D/C, P1_5 RESET, P1_7 backlight): GPIO outputs, state kept.
    if ((error = rmw(dev_rail, 0x05, LCD_MASK, false)) != ESP_OK
        || (error = rmw(dev_rail, 0x13, LCD_MASK, true)) != ESP_OK
        || (error = read_reg(dev_rail, 0x03, &lcd_out)) != ESP_OK) {
        return error;
    }
    return ESP_OK;
}

static bool IRAM_ATTR on_slot(gptimer_handle_t handle, const gptimer_alarm_event_data_t *event, void *arg) {
    (void)handle;
    (void)event;
    (void)arg;
    BaseType_t woken = pdFALSE;
    ++slot_counter;
    vTaskNotifyGiveFromISR(task, &woken);
    return woken == pdTRUE;
}

// PWM task loop: no allocation, no formatting, no floating point. All arithmetic is integer.
static void pwm_task(void *arg) {
    (void)arg;
    uint32_t window_slots = 0;
    int64_t window_start = esp_timer_get_time();
    uint32_t last = NO_WORD;
    for (;;) {
        ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(500));
        xSemaphoreTake(lock, portMAX_DELAY);
        bool running = timer_running;
        uint32_t word = words[running ? (slot_counter % BOARD_IO_LEVELS) : 0];
        if (word != last) {
            int64_t start = esp_timer_get_time();
            if (write_sink((uint16_t)word) == ESP_OK) {
                last = word;
            } else {
                ++stat_errors;
                last = NO_WORD;
            }
            uint32_t took = (uint32_t)(esp_timer_get_time() - start);
            if (took > stat_max_slot_us) {
                stat_max_slot_us = took;
            }
        }
        xSemaphoreGive(lock);
        int64_t now = esp_timer_get_time();
        if (running) {
            ++window_slots;
            if (now - window_start >= STATS_WINDOW_US) {
                stat_frame_hz = (uint32_t)((uint64_t)window_slots * 1000000u
                    / ((uint64_t)BOARD_IO_LEVELS * (uint64_t)(now - window_start)));
                window_slots = 0;
                window_start = now;
            }
        } else {
            stat_frame_hz = 0;
            window_slots = 0;
            window_start = now;
        }
    }
}

static void init_task(void *arg) {
    esp_err_t error = configure();
    if (error == ESP_OK) {
        gptimer_config_t timer_config = {
            .clk_src = GPTIMER_CLK_SRC_DEFAULT,
            .direction = GPTIMER_COUNT_UP,
            .resolution_hz = 1000000,
        };
        gptimer_alarm_config_t alarm = {.alarm_count = SLOT_US, .reload_count = 0,
                                        .flags.auto_reload_on_alarm = true};
        gptimer_event_callbacks_t callbacks = {.on_alarm = on_slot};
        if (gptimer_new_timer(&timer_config, &timer) != ESP_OK
            || gptimer_register_event_callbacks(timer, &callbacks, NULL) != ESP_OK
            || gptimer_enable(timer) != ESP_OK
            || gptimer_set_alarm_action(timer, &alarm) != ESP_OK) {
            error = ESP_FAIL;
        }
    }
    if (error != ESP_OK) {
        ++stat_errors;
        vTaskSuspend(NULL);
    }
    is_ready = true;
    pwm_task(arg);
}

void board_io_start(void) {
    lock = xSemaphoreCreateMutexStatic(&lock_storage);
    for (size_t i = 0; i < BOARD_IO_LEVELS; ++i) {
        words[i] = ALL_HIGH;
    }
    task = xTaskCreateStaticPinnedToCore(init_task, "board_io", sizeof(task_stack), NULL,
        BOARD_IO_TASK_PRIORITY, task_stack, &task_storage, BOARD_IO_CORE);
}

bool board_io_ready(void) {
    return is_ready;
}

// duty 0..16 from an 8-bit value: brightness scale, then gamma 2 (v^2), rounded.
static uint8_t duty_of(uint8_t value, uint8_t percent) {
    uint32_t v = ((uint32_t)value * percent + 50) / 100;
    if (v == 0) {
        return 0;
    }
    uint32_t duty = (v * v * BOARD_IO_LEVELS + 32512) / 65025;
    return duty ? duty : 1;
}

// Caller holds `lock`. Rebuilds the slot table and starts or stops the slot timer.
static void apply_locked(const uint8_t *rgb) {
    uint16_t table[BOARD_IO_LEVELS];
    bool dynamic = false;
    for (size_t slot = 0; slot < BOARD_IO_LEVELS; ++slot) {
        table[slot] = ALL_HIGH;
    }
    for (size_t led = 0; led < BOARD_IO_LEDS; ++led) {
        for (size_t colour = 0; colour < 3; ++colour) {
            uint8_t duty = duty_of(rgb[led * 3 + colour], brightness);
            if (duty > 0 && duty < BOARD_IO_LEVELS) {
                dynamic = true;
            }
            for (size_t slot = 0; slot < duty; ++slot) {
                table[slot] &= (uint16_t)~(1u << die[led][colour]);
            }
        }
    }
    portENTER_CRITICAL(&table_lock);
    for (size_t slot = 0; slot < BOARD_IO_LEVELS; ++slot) {
        words[slot] = table[slot];
    }
    portEXIT_CRITICAL(&table_lock);
    if (dynamic && !timer_running) {
        timer_running = true;
        gptimer_start(timer);
    } else if (!dynamic && timer_running) {
        gptimer_stop(timer);
        timer_running = false;
    }
    xTaskNotifyGive(task);  // static case: one write of words[0], then the task idles
}

static bool leds_locked(const uint8_t *rgb, bool app) {
    if (!is_ready || app != owner_app) {
        return false;
    }
    xSemaphoreTake(lock, portMAX_DELAY);
    memcpy(last_rgb, rgb, sizeof(last_rgb));
    have_rgb = true;
    apply_locked(last_rgb);
    xSemaphoreGive(lock);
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
    xSemaphoreTake(lock, portMAX_DELAY);
    brightness = percent;
    if (have_rgb) {
        apply_locked(last_rgb);
    }
    xSemaphoreGive(lock);
}

uint8_t board_io_brightness(void) {
    return brightness;
}

bool board_io_lcd_pins(uint8_t set_mask, uint8_t clear_mask) {
    if (!is_ready) {
        return false;
    }
    bool ok = true;
    xSemaphoreTake(lock, portMAX_DELAY);
    uint8_t out = (uint8_t)((lcd_out | set_mask) & ~clear_mask);
    if (out != lcd_out) {
        if (write_reg(dev_rail, 0x03, out) == ESP_OK) {
            lcd_out = out;
        } else {
            ++stat_errors;
            ok = false;
        }
    }
    xSemaphoreGive(lock);
    return ok;
}

board_io_health_t board_io_health(void) {
    board_io_health_t health = {
        .frame_hz = stat_frame_hz,
        .i2c_errors = stat_errors,
        .max_slot_us = stat_max_slot_us,
        .ready = is_ready,
    };
    return health;
}
