/* SPDX-License-Identifier: MIT */
#include "peripherals.h"

#include <string.h>

#include "esp_rom_sys.h"
#include "esp_timer.h"
#include "esp_wifi.h"
#include "freertos/FreeRTOS.h"
#include "freertos/idf_additions.h"
#include "freertos/task.h"

#include "chassis_sense.h"
#include "color_light.h"
#include "mbuild.h"
#include "mbuild_frames.h"
#include "motion.h"
#include "quad_color.h"
#include "shield_supervisor.h"
#include "ultrasonic.h"
#if OPENMBOT_BOARD_IO
#include "board_io.h"
#endif
#if OPENMBOT_IMU
#include "imu.h"
#endif
#if OPENMBOT_AUDIO
#include "audio.h"
#endif
#if OPENMBOT_GAMEPAD
#include "gamepad.h"
#endif
#if OPENMBOT_POWER
#include "power.h"
#endif

#define PERIPH_STACK_BYTES 4096
#define PERIPH_PERIOD_MS 200
#define LCD_BACKLIGHT_BIT (1 << 7)
#define STANDBY_SONAR_PERIOD_MS 200

static TaskHandle_t task_handle;
static portMUX_TYPE lock = portMUX_INITIALIZER_UNLOCKED;
static periph_table_t table;
static bool estimator_paused;
static uint32_t cpu_value;                    // 0 = auto (240)
static volatile bool panel_awake_wanted = true;
static volatile periph_state_t panel_actual = PERIPH_UNKNOWN;
static volatile bool sonar_polling = true;
static volatile bool started;
static color_light_t light;                 // colour sensor LEDs (guarded by `lock`)
static uint8_t light_effective;
static uint8_t light_frame[COLOR_LIGHT_FRAME_MAX];
static size_t light_frame_length;

bool openmbot_sonar_polling_enabled(void) {
    return sonar_polling;
}

bool openmbot_lcd_panel_awake_wanted(void) {
    return panel_awake_wanted;
}

void openmbot_peripheral_report(periph_id_t id, periph_state_t state) {
    if (id == PERIPH_LCD_PANEL) {
        panel_actual = state;
    }
}

static power_level_t current_level(void) {
    #if OPENMBOT_POWER
    return openmbot_power_level();
    #else
    return POWER_ACTIVE;
    #endif
}

static void build_context(periph_context_t *ctx) {
    memset(ctx, 0, sizeof(*ctx));
    ctx->level = current_level();
    ctx->attention = openmbot_shield_status().needs_power_cycle;
    #if OPENMBOT_GAMEPAD
    ctx->gamepad_mode = openmbot_gamepad_mode_get();
    #endif
    const openmbot_motion_status_t motion = openmbot_motion_status();
    ctx->in_motion = motion.owner != 0 || motion.driving;
    ctx->estimator_paused = estimator_paused;
}

static void apply_wifi(periph_state_t want, power_level_t level, periph_mode_t mode) {
    if (want == PERIPH_OFF) {
        esp_wifi_disconnect();
        esp_wifi_stop();
        return;
    }
    wifi_mode_t wifi_mode;
    if (esp_wifi_get_mode(&wifi_mode) != ESP_OK) {
        return;  // never initialised (no /wifi.json)
    }
    if (mode == PERIPH_MODE_ON && esp_wifi_set_ps(WIFI_PS_NONE) == ESP_ERR_WIFI_NOT_STARTED) {
        esp_wifi_start();  // only an explicit "on" restarts a radio that was stopped
        esp_wifi_connect();
    }
    if (want == PERIPH_REDUCED) {
        esp_wifi_set_ps(level == POWER_STANDBY || level == POWER_DEEP ? WIFI_PS_MAX_MODEM : WIFI_PS_MIN_MODEM);
    } else if (want == PERIPH_ON) {
        esp_wifi_set_ps(WIFI_PS_NONE);
    }
}

static void apply_sonar(periph_state_t want) {
    if (want == PERIPH_OFF) {
        sonar_polling = false;
        ultrasonic_configure(&g_ultrasonic, MBUILD_REPORT_OFF, 0);
        if (g_ultrasonic.block != 0) {
            uint8_t frame[MBUILD_FRAME_MAX];
            static const uint8_t eyes_off[8] = {0};
            mbuild_write_frame(frame, mbuild_frame_report_mode(frame, g_ultrasonic.block, MBUILD_TYPE_LED_ULTRASONIC,
                MBUILD_CMD_ULTRASONIC_REPORT, MBUILD_REPORT_OFF, 0));
            mbuild_write_frame(frame, mbuild_frame_sonar_eyes(frame, g_ultrasonic.block, eyes_off));
        }
        return;
    }
    sonar_polling = true;
    ultrasonic_configure(&g_ultrasonic, MBUILD_REPORT_PERIODIC,
        want == PERIPH_REDUCED ? STANDBY_SONAR_PERIOD_MS : ULTRASONIC_DEFAULT_PERIOD_MS);
}

static void apply_color(periph_state_t want) {
    if (want == PERIPH_OFF) {
        quad_color_configure(&g_quad_color, MBUILD_REPORT_OFF, 0);  // the light follows in color_light_service()
        return;
    }
    quad_color_configure(&g_quad_color, MBUILD_REPORT_ON_CHANGE, QUAD_COLOR_DEFAULT_PERIOD_MS);
}

// Colour-sensor LEDs: brightness from the user's request and the auto caps (color_light.h). Runs every pass of the
// peripherals task; a frame goes out only when the brightness or the colour changed.
static void color_light_service(int64_t now_us, power_level_t level) {
    uint8_t frame[MBUILD_FRAME_MAX];
    size_t length = 0;
    portENTER_CRITICAL(&lock);
    const bool sensor_on = table.applied_want[PERIPH_COLOR] != PERIPH_OFF;
    const uint8_t pct = color_light_effective_pct(&light, sensor_on, level == POWER_IDLE,
        level == POWER_STANDBY || level == POWER_DEEP, now_us);
    light_effective = pct;
    if (g_quad_color.block != 0 && color_light_needs_send(&light, pct)) {
        uint8_t values[3];
        color_light_values(&light, pct, values);
        length = mbuild_frame_color_rgb(frame, g_quad_color.block, MBUILD_TYPE_QUAD_COLOR, values[0], values[1], values[2]);
        memcpy(light_frame, frame, length);
        light_frame_length = length;
        color_light_mark_sent(&light, pct);
    }
    portEXIT_CRITICAL(&lock);
    if (length != 0) {
        mbuild_write_frame(frame, length);
    }
}

void openmbot_color_light_set_brightness(int pct, bool autom) {
    portENTER_CRITICAL(&lock);
    if (pct >= 0) {
        light.user_pct = color_light_clamp_pct(pct);
    }
    light.autom = autom;
    portEXIT_CRITICAL(&lock);
    openmbot_peripherals_wake();
}

void openmbot_color_light_set_rgb(uint8_t r, uint8_t g, uint8_t b) {
    portENTER_CRITICAL(&lock);
    light.r = r;
    light.g = g;
    light.b = b;
    light.dirty = true;
    portEXIT_CRITICAL(&lock);
    openmbot_peripherals_wake();
}

void openmbot_color_light_set_off_value(uint8_t value) {
    portENTER_CRITICAL(&lock);
    light.off_value = value & 0x7f;
    light.dirty = true;
    portEXIT_CRITICAL(&lock);
    openmbot_peripherals_wake();
}

void openmbot_color_light_note_consumer(void) {
    const int64_t now_us = esp_timer_get_time();
    portENTER_CRITICAL(&lock);
    const bool was_idle = now_us - light.consumer_us >= COLOR_LIGHT_IDLE_OFF_US;
    color_light_note_consumer(&light, now_us);
    portEXIT_CRITICAL(&lock);
    if (was_idle) {
        openmbot_peripherals_wake();  // lights back on at once, not at the next 200 ms pass
    }
}

openmbot_color_light_state_t openmbot_color_light_state(void) {
    portENTER_CRITICAL(&lock);
    const openmbot_color_light_state_t state = {light.user_pct, light_effective, light.applied_pct, light.autom,
                                               light.r, light.g, light.b};
    portEXIT_CRITICAL(&lock);
    return state;
}

size_t openmbot_color_light_last_frame(uint8_t *out, size_t capacity) {
    portENTER_CRITICAL(&lock);
    const size_t length = light_frame_length < capacity ? light_frame_length : capacity;
    memcpy(out, light_frame, length);
    portEXIT_CRITICAL(&lock);
    return length;
}

// Applies one peripheral. Runs in the peripherals task, outside the table lock.
static void apply(periph_id_t id, periph_state_t want, periph_mode_t mode, power_level_t level) {
    switch (id) {
    case PERIPH_LCD_BACKLIGHT:
        #if OPENMBOT_BOARD_IO
        board_io_lcd_pins(want == PERIPH_OFF ? 0 : LCD_BACKLIGHT_BIT, want == PERIPH_OFF ? LCD_BACKLIGHT_BIT : 0);
        #endif
        break;
    case PERIPH_LCD_PANEL:
        panel_awake_wanted = want != PERIPH_OFF;  // status_display.py performs SLPIN / SLPOUT and reports back
        break;
    case PERIPH_LEDS:
        #if OPENMBOT_BOARD_IO
        board_io_leds_enable(want != PERIPH_OFF);
        #endif
        break;
    case PERIPH_IMU:
        #if OPENMBOT_IMU
        openmbot_imu_set_low_power(want == PERIPH_OFF);
        #endif
        break;
    case PERIPH_SONAR:
        apply_sonar(want);
        break;
    case PERIPH_COLOR:
        apply_color(want);
        break;
    case PERIPH_AUDIO:
    case PERIPH_MIC:
        #if OPENMBOT_AUDIO
        if (want == PERIPH_OFF) {
            // Auto only releases the channels (the next tone / capture brings them back); an explicit off keeps them down.
            openmbot_audio_power(id == PERIPH_AUDIO, mode == PERIPH_MODE_OFF);
            openmbot_audio_release();
        } else {
            openmbot_audio_power(id == PERIPH_AUDIO, false);
        }
        #endif
        break;
    case PERIPH_BLUETOOTH:
        #if OPENMBOT_GAMEPAD
        if (mode != PERIPH_MODE_AUTO) {  // auto mirrors the gamepad mode, nothing to apply
            openmbot_gamepad_mode_set(want != PERIPH_OFF);
        }
        #endif
        break;
    case PERIPH_WIFI:
        apply_wifi(want, level, mode);
        break;
    case PERIPH_CPU:
        #if OPENMBOT_POWER
        openmbot_power_set_cpu_max(cpu_value != 0 ? cpu_value : 240);
        #endif
        break;
    default:
        break;
    }
}

static periph_state_t read_actual(periph_id_t id) {
    switch (id) {
    case PERIPH_LCD_BACKLIGHT:
        #if OPENMBOT_BOARD_IO
        return (board_io_lcd_state() & LCD_BACKLIGHT_BIT) ? PERIPH_ON : PERIPH_OFF;
        #else
        return PERIPH_UNKNOWN;
        #endif
    case PERIPH_LCD_PANEL:
        return panel_actual;
    case PERIPH_LEDS:
        #if OPENMBOT_BOARD_IO
        return board_io_leds_enabled() ? PERIPH_ON : PERIPH_OFF;
        #else
        return PERIPH_UNKNOWN;
        #endif
    case PERIPH_IMU:
        #if OPENMBOT_IMU
        return openmbot_imu_low_power_active() ? PERIPH_OFF : PERIPH_ON;
        #else
        return PERIPH_UNKNOWN;
        #endif
    case PERIPH_SONAR:
        if (!sonar_polling || g_ultrasonic.mode == MBUILD_REPORT_OFF) {
            return sonar_polling ? PERIPH_ON : PERIPH_OFF;
        }
        return g_ultrasonic.period_ms >= STANDBY_SONAR_PERIOD_MS ? PERIPH_REDUCED : PERIPH_ON;
    case PERIPH_COLOR:
        return g_quad_color.mode == MBUILD_REPORT_OFF ? PERIPH_OFF : PERIPH_ON;
    case PERIPH_AUDIO:
    case PERIPH_MIC: {
        #if OPENMBOT_AUDIO
        bool tx, rx, tx_blocked, rx_blocked;
        openmbot_audio_hw_state(&tx, &rx, &tx_blocked, &rx_blocked);
        return (id == PERIPH_AUDIO ? tx : rx) ? PERIPH_ON : PERIPH_OFF;
        #else
        return PERIPH_UNKNOWN;
        #endif
    }
    case PERIPH_BLUETOOTH:
        #if OPENMBOT_GAMEPAD
        return openmbot_gamepad_radio_busy() ? PERIPH_ON : PERIPH_OFF;
        #else
        return PERIPH_UNKNOWN;
        #endif
    case PERIPH_WIFI: {
        wifi_mode_t mode;
        if (esp_wifi_get_mode(&mode) != ESP_OK) {
            return PERIPH_UNKNOWN;
        }
        wifi_ps_type_t ps;
        const esp_err_t error = esp_wifi_get_ps(&ps);
        if (error == ESP_ERR_WIFI_NOT_STARTED) {
            return PERIPH_OFF;
        }
        return error != ESP_OK ? PERIPH_UNKNOWN : ps == WIFI_PS_NONE ? PERIPH_ON : PERIPH_REDUCED;
    }
    case PERIPH_CPU:
        return PERIPH_ON;
    default:
        return PERIPH_UNKNOWN;
    }
}

static void periph_task(void *arg) {
    (void)arg;
    for (;;) {
        ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(PERIPH_PERIOD_MS));
        openmbot_chassis_sense_poll(esp_timer_get_time());
        periph_context_t ctx;
        build_context(&ctx);
        uint32_t changed;
        periph_mode_t modes[PERIPH_COUNT];
        periph_state_t wants[PERIPH_COUNT];
        portENTER_CRITICAL(&lock);
        changed = periph_table_step(&table, &ctx);
        memcpy(modes, table.mode, sizeof(modes));
        memcpy(wants, table.applied_want, sizeof(wants));
        portEXIT_CRITICAL(&lock);
        for (int id = 0; id < PERIPH_COUNT; ++id) {
            if (changed & (1u << id)) {
                apply((periph_id_t)id, wants[id], modes[id], ctx.level);
            }
        }
        color_light_service(esp_timer_get_time(), ctx.level);
        periph_state_t actual[PERIPH_COUNT];
        for (int id = 0; id < PERIPH_COUNT; ++id) {
            actual[id] = read_actual((periph_id_t)id);
        }
        portENTER_CRITICAL(&lock);
        memcpy(table.actual, actual, sizeof(actual));
        portEXIT_CRITICAL(&lock);
    }
}

void openmbot_peripherals_wake(void) {
    if (task_handle != NULL) {
        xTaskNotifyGive(task_handle);
    }
}

void openmbot_peripherals_start(void) {
    periph_table_init(&table);
    color_light_init(&light, esp_timer_get_time());
    xTaskCreatePinnedToCore(periph_task, "periph", PERIPH_STACK_BYTES, NULL, 2, &task_handle, 1);
    started = task_handle != NULL;
}

peripherals_snapshot_t openmbot_peripherals_snapshot(void) {
    peripherals_snapshot_t snap;
    portENTER_CRITICAL(&lock);
    memcpy(snap.mode, table.mode, sizeof(snap.mode));
    memcpy(snap.want, table.applied_want, sizeof(snap.want));
    memcpy(snap.actual, table.actual, sizeof(snap.actual));
    snap.estimator_paused = estimator_paused;
    snap.cpu_max_mhz = (uint16_t)(cpu_value != 0 ? cpu_value : 240);
    portEXIT_CRITICAL(&lock);
    snap.cpu_mhz = (uint16_t)esp_rom_get_cpu_ticks_per_us();
    return snap;
}

periph_set_result_t openmbot_peripheral_set(periph_id_t id, periph_mode_t mode, uint32_t value, bool force) {
    if ((unsigned)id >= PERIPH_COUNT) {
        return PERIPH_SET_BAD_ID;
    }
    if ((unsigned)mode > PERIPH_MODE_OFF) {
        return PERIPH_SET_BAD_VALUE;
    }
    if (id == PERIPH_CPU && mode != PERIPH_MODE_AUTO && value != 80 && value != 160 && value != 240) {
        return PERIPH_SET_BAD_VALUE;
    }
    if (id == PERIPH_COLOR && value > 101) {
        return PERIPH_SET_BAD_VALUE;  // value 0 = brightness unchanged, 1..101 = brightness 0..100 %
    }
    if (id == PERIPH_IMU && mode == PERIPH_MODE_OFF && !force) {
        return PERIPH_SET_NEEDS_FORCE;  // always-on estimation: only an explicit pause may stop the gyro
    }
    portENTER_CRITICAL(&lock);
    table.mode[id] = mode;
    if (id == PERIPH_IMU) {
        estimator_paused = mode == PERIPH_MODE_OFF;
    }
    if (id == PERIPH_COLOR && value >= 1) {
        light.user_pct = color_light_clamp_pct((int)value - 1);
    }
    if (id == PERIPH_CPU) {
        cpu_value = mode == PERIPH_MODE_AUTO ? 0 : value;
        table.applied_want[id] = PERIPH_UNKNOWN;  // re-apply even when the want did not change
    }
    portEXIT_CRITICAL(&lock);
    if (task_handle != NULL) {
        xTaskNotifyGive(task_handle);
    }
    return PERIPH_SET_OK;
}

// C ABI used by hw_command.c (so the command validation is host-testable without these headers).
int openmbot_hw_peripheral_set(int id, int mode, uint32_t value, bool force) {
    return (int)openmbot_peripheral_set((periph_id_t)id, (periph_mode_t)mode, value, force);
}

// C ABI used by hw_command.c: the speaker-pin test (MAV_CMD_USER_4). 2 = no audio in this image.
int openmbot_hw_audio_test(int pin, int hz, int ms, bool keep) {
    #if OPENMBOT_AUDIO
    return openmbot_audio_test_request(pin, hz, ms, keep);
    #else
    (void)pin; (void)hz; (void)ms; (void)keep;
    return 2;
    #endif
}

bool openmbot_hw_park_sound(uint32_t hold_ms) {
    #if OPENMBOT_AUDIO
    return openmbot_audio_park_lease(hold_ms);
    #else
    return hold_ms == 0;
    #endif
}
