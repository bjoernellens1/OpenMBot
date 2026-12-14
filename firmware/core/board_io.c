// CyberPi board I/O and LED PWM. Design notes (also docs/LED.md):
//  - Binary code modulation: 4 bit planes of 1,2,4,8 units (UNIT_US = 125 us, frame 1.875 ms,
//    about 533 Hz). Duty 0..15 per channel; plane p is lit when bit p of the duty is set.
//    At most 4 plane changes per frame, so a late write mostly stretches one plane.
//  - FreeRTOS tick is 100 Hz, so a 1 MHz GPTimer is rescheduled per plane from its own
//    alarm callback (absolute alarm = previous alarm + plane duration; if that is already
//    past it is clamped and counted as late). The callback only notifies the task.
//  - The PWM task is the only code touching the I2C bus after init. It writes only the
//    sink register (P0 0x02 / P1 0x03) whose byte changed, one 2-byte transaction each.
//    There is no mutex shared with the task: leds()/brightness publish a prepared plane
//    table under a spinlock and the task adopts it at a frame boundary; lcd_pins() publishes
//    a target and waits (bounded) for the task to apply it between planes.
//  - Task priority 4: below acquisition (5) and control (6).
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
#define BOARD_IO_CORE 1  // keep off CPU0 (control + acquisition)
#define BOARD_IO_STACK_BYTES 6144
#define SDA_GPIO 19
#define SCL_GPIO 18
#define I2C_HZ 400000
#define I2C_TIMEOUT_MS 10
#define UNIT_US 250  // a 2-byte i2c_master write takes > 125 us on hardware (late planes every frame)
#define MIN_ALARM_US 20
#define LCD_WAIT_MS 100
#define STATS_WINDOW_US 1000000
#define FULL_DUTY BOARD_IO_LEVELS

#define ADDR_RAIL 0x58
#define ADDR_SINK 0x5B
#define LCD_MASK ((1 << 4) | (1 << 5) | (1 << 7))
#define SINK_MASK 0x7FFFu  // channel 15 unused (channel 8 is LED1 red)
#define RAIL_MASK (0xFFFFu & ~((1u << 12) | (1u << 13) | (1u << 15)))
#define ALL_HIGH 0xFFFFu

// (R, G, B) sink channels of LED1..LED5 (matches status_display._DIE); channel n = P0_n, n<8, else P1_(n-8).
static const uint8_t die[BOARD_IO_LEDS][3] = {
    {8, 9, 10}, {11, 0, 1}, {2, 3, 4}, {5, 6, 7}, {12, 13, 14},  // camera-verified; channel 15 unused
};
static const uint8_t rail_dim[] = {0x20, 0x21, 0x22, 0x23, 0x24, 0x25, 0x26, 0x27, 0x28, 0x29, 0x2A, 0x2B, 0x2E};
static const uint8_t plane_units[BOARD_IO_PLANES] = {1, 2, 4, 8};

static i2c_master_bus_handle_t bus;
static i2c_master_dev_handle_t dev_rail, dev_sink;
static SemaphoreHandle_t api_lock;  // serialises API callers only; the task never takes it
static StaticSemaphore_t api_lock_storage;
static SemaphoreHandle_t lcd_done;
static StaticSemaphore_t lcd_done_storage;
static StaticTask_t task_storage;
static StackType_t task_stack[BOARD_IO_STACK_BYTES / sizeof(StackType_t)];
static TaskHandle_t task;
static gptimer_handle_t timer;
static portMUX_TYPE pending_lock = portMUX_INITIALIZER_UNLOCKED;

// Published by API callers under pending_lock, adopted by the task.
static uint16_t pending_words[BOARD_IO_PLANES];
static bool pending_dynamic;
static bool pending_valid;
static uint8_t lcd_target;

static volatile uint32_t cur_plane;  // plane that started at the last alarm (written by the ISR)
static volatile uint32_t isr_frames;
static volatile uint32_t isr_late;
static volatile bool is_ready;
static volatile uint8_t lcd_applied;  // task-owned shadow of 0x58 P1 output
static bool owner_app;
static uint8_t brightness = 100;
static uint8_t last_rgb[BOARD_IO_LEDS * 3];
static bool have_rgb;

static volatile uint32_t stat_frame_hz, stat_errors, stat_max_slot_us, stat_missed;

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
        || (error = write_reg(dev_sink, 0x02, 0xFF)) != ESP_OK
        || (error = write_reg(dev_sink, 0x03, 0xFF)) != ESP_OK) {
        return error;
    }
    // 0x58 rail: LED mode only on the non-LCD channels, full DIM.
    const uint16_t rail = (uint16_t)RAIL_MASK;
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
    uint8_t out;
    if ((error = rmw(dev_rail, 0x05, LCD_MASK, false)) != ESP_OK
        || (error = rmw(dev_rail, 0x13, LCD_MASK, true)) != ESP_OK
        || (error = read_reg(dev_rail, 0x03, &out)) != ESP_OK) {
        return error;
    }
    lcd_applied = out;
    lcd_target = out;
    return ESP_OK;
}

static bool IRAM_ATTR on_plane(gptimer_handle_t handle, const gptimer_alarm_event_data_t *event, void *arg) {
    uint32_t next = (cur_plane + 1) % BOARD_IO_PLANES;
    cur_plane = next;
    if (next == 0) {
        ++isr_frames;
    }
    uint64_t target = event->alarm_value + (uint64_t)plane_units[next] * UNIT_US;
    uint64_t now = 0;
    gptimer_get_raw_count(handle, &now);
    if (target < now + MIN_ALARM_US) {
        target = now + MIN_ALARM_US;  // already past: a one-shot alarm in the past would never fire
        ++isr_late;
    }
    gptimer_alarm_config_t alarm = {.alarm_count = target};
    gptimer_set_alarm_action(handle, &alarm);
    BaseType_t woken = pdFALSE;
    vTaskNotifyGiveFromISR(task, &woken);
    return woken == pdTRUE;
}

static void timer_begin(void) {
    gptimer_alarm_config_t alarm = {.alarm_count = (uint64_t)plane_units[0] * UNIT_US};
    cur_plane = 0;
    gptimer_set_raw_count(timer, 0);
    gptimer_set_alarm_action(timer, &alarm);
    gptimer_start(timer);
}

// PWM task loop: no allocation, no formatting, no floating point, no lock shared with callers.
static void pwm_task(void *arg) {
    (void)arg;
    uint16_t words[BOARD_IO_PLANES];
    uint8_t shadow[2] = {0xFF, 0xFF};  // sink output registers as last written
    bool running = false;
    uint32_t window_frames = 0;
    int64_t window_start = esp_timer_get_time();
    for (size_t i = 0; i < BOARD_IO_PLANES; ++i) {
        words[i] = ALL_HIGH;
    }
    for (;;) {
        uint32_t wakes = ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(500));
        if (wakes > 1 && running) {
            stat_missed += wakes - 1;
        }
        uint32_t plane = running ? cur_plane : 0;
        if (!running || plane == 0) {
            bool adopt, dynamic;
            portENTER_CRITICAL(&pending_lock);
            adopt = pending_valid;
            dynamic = pending_dynamic;
            if (adopt) {
                for (size_t i = 0; i < BOARD_IO_PLANES; ++i) {
                    words[i] = pending_words[i];
                }
                pending_valid = false;
            }
            portEXIT_CRITICAL(&pending_lock);
            if (adopt) {
                if (dynamic && !running) {
                    timer_begin();
                    running = true;
                    plane = 0;
                } else if (!dynamic && running) {
                    gptimer_stop(timer);
                    running = false;
                    plane = 0;
                }
            }
        }
        int64_t start = esp_timer_get_time();
        uint16_t word = words[plane];
        for (size_t half = 0; half < 2; ++half) {
            uint8_t byte = (uint8_t)(word >> (8 * half));
            if (byte != shadow[half]) {
                if (write_reg(dev_sink, (uint8_t)(0x02 + half), byte) == ESP_OK) {
                    shadow[half] = byte;
                } else {
                    ++stat_errors;
                    shadow[half] = (uint8_t)~byte;  // force a rewrite
                }
            }
        }
        uint8_t target;
        portENTER_CRITICAL(&pending_lock);
        target = lcd_target;
        portEXIT_CRITICAL(&pending_lock);
        if (target != lcd_applied) {
            if (write_reg(dev_rail, 0x03, target) == ESP_OK) {
                lcd_applied = target;
            } else {
                ++stat_errors;
            }
            xSemaphoreGive(lcd_done);
        }
        uint32_t took = (uint32_t)(esp_timer_get_time() - start);
        if (took > stat_max_slot_us) {
            stat_max_slot_us = took;
        }
        if (running) {
            int64_t now = esp_timer_get_time();
            if (now - window_start >= STATS_WINDOW_US) {
                uint32_t frames = isr_frames;
                stat_frame_hz = (uint32_t)((uint64_t)(frames - window_frames) * 1000000u
                    / (uint64_t)(now - window_start));
                window_frames = frames;
                window_start = now;
            }
        } else {
            stat_frame_hz = 0;
            window_frames = isr_frames;
            window_start = esp_timer_get_time();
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
        gptimer_event_callbacks_t callbacks = {.on_alarm = on_plane};
        if (gptimer_new_timer(&timer_config, &timer) != ESP_OK
            || gptimer_register_event_callbacks(timer, &callbacks, NULL) != ESP_OK
            || gptimer_enable(timer) != ESP_OK) {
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
    api_lock = xSemaphoreCreateMutexStatic(&api_lock_storage);
    lcd_done = xSemaphoreCreateBinaryStatic(&lcd_done_storage);
    for (size_t i = 0; i < BOARD_IO_PLANES; ++i) {
        pending_words[i] = ALL_HIGH;
    }
    task = xTaskCreateStaticPinnedToCore(init_task, "board_io", sizeof(task_stack), NULL,
        BOARD_IO_TASK_PRIORITY, task_stack, &task_storage, BOARD_IO_CORE);
}

bool board_io_ready(void) {
    return is_ready;
}

// duty 0..15 from an 8-bit value: brightness scale, then gamma 2 (v^2), rounded.
static uint8_t duty_of(uint8_t value, uint8_t percent) {
    uint32_t v = ((uint32_t)value * percent + 50) / 100;
    if (v == 0) {
        return 0;
    }
    uint32_t duty = (v * v * FULL_DUTY + 32512) / 65025;
    return duty ? duty : 1;
}

// Caller holds api_lock. Builds the plane table and publishes it for the task.
static void publish_locked(const uint8_t *rgb) {
    uint16_t table[BOARD_IO_PLANES];
    bool dynamic = false;
    for (size_t plane = 0; plane < BOARD_IO_PLANES; ++plane) {
        table[plane] = ALL_HIGH;
    }
    for (size_t led = 0; led < BOARD_IO_LEDS; ++led) {
        for (size_t colour = 0; colour < 3; ++colour) {
            uint8_t duty = duty_of(rgb[led * 3 + colour], brightness);
            if (duty > 0 && duty < FULL_DUTY) {
                dynamic = true;
            }
            for (size_t plane = 0; plane < BOARD_IO_PLANES; ++plane) {
                if (duty & (1u << plane)) {
                    table[plane] &= (uint16_t)~(1u << die[led][colour]);
                }
            }
        }
    }
    portENTER_CRITICAL(&pending_lock);
    for (size_t plane = 0; plane < BOARD_IO_PLANES; ++plane) {
        pending_words[plane] = table[plane];
    }
    pending_dynamic = dynamic;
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

// Waits (bounded) until the task has written 0x58 P1; D/C must be on the bus before SPI data.
bool board_io_lcd_pins(uint8_t set_mask, uint8_t clear_mask) {
    if (!is_ready) {
        return false;
    }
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

board_io_health_t board_io_health(void) {
    board_io_health_t health = {
        .frame_hz = stat_frame_hz,
        .i2c_errors = stat_errors,
        .max_slot_us = stat_max_slot_us,
        .late = isr_late + stat_missed,
        .ready = is_ready,
    };
    return health;
}
