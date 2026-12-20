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
#include "events.h"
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
    wifi_mode_t wifi_mode = WIFI_MODE_NULL;
    const bool initialized = esp_wifi_get_mode(&wifi_mode) == ESP_OK && wifi_mode != WIFI_MODE_NULL;
    const bool has_sta = wifi_mode == WIFI_MODE_STA || wifi_mode == WIFI_MODE_APSTA;
    const bool has_ap = wifi_mode == WIFI_MODE_AP || wifi_mode == WIFI_MODE_APSTA;
    if (want == PERIPH_OFF) {
        if (!initialized) {
            return;
        }
        if (has_sta) {
            wifi_ap_record_t access_point;
            if (esp_wifi_sta_get_ap_info(&access_point) == ESP_OK) {
                openmbot_event_post(6, "goodbye Wi-Fi off");
                vTaskDelay(pdMS_TO_TICKS(100));  // allow a MAVLink transmit tick before stopping the radio
            }
            esp_wifi_disconnect();
        }
        esp_wifi_stop();
        return;
    }
    if (!initialized) {
        return;  // never initialised (no /wifi.json and no maintenance AP)
    }
    if (mode == PERIPH_MODE_ON) {
        wifi_ps_type_t ps;
        esp_err_t probe = has_sta ? esp_wifi_get_ps(&ps) : ESP_OK;
        if (has_ap && !has_sta) {
            wifi_sta_list_t clients;
            probe = esp_wifi_ap_get_sta_list(&clients);
        }
        if (probe == ESP_ERR_WIFI_NOT_STARTED) {
            esp_wifi_start();  // only an explicit "on" restarts a radio that was stopped
            if (has_sta) {
                esp_wifi_connect();
            }
        }
    }
    // SoftAP beacons cannot modem-sleep; only adjust STA power-save in pure STA mode.
    if (!has_sta || has_ap) {
        return;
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
        quad_color_configure(&g_quad_color, MBUILD_REPORT_OFF, 0);  // the module has no LED off/dim control (docs/DRIVERS.md)
        return;
    }
    quad_color_configure(&g_quad_color, MBUILD_REPORT_ON_CHANGE, QUAD_COLOR_DEFAULT_PERIOD_MS);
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
        if (mode == WIFI_MODE_NULL) {
            return PERIPH_OFF;
        }
        if (mode == WIFI_MODE_AP) {
            wifi_sta_list_t clients;
            const esp_err_t ap_err = esp_wifi_ap_get_sta_list(&clients);
            return ap_err == ESP_ERR_WIFI_NOT_STARTED ? PERIPH_OFF : ap_err == ESP_OK ? PERIPH_ON : PERIPH_UNKNOWN;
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
    if (id == PERIPH_COLOR && value != 0) {
        return PERIPH_SET_BAD_VALUE;  // quad colour LED brightness is unsupported (docs/DRIVERS.md)
    }
    if (id == PERIPH_IMU && mode == PERIPH_MODE_OFF && !force) {
        return PERIPH_SET_NEEDS_FORCE;  // always-on estimation: only an explicit pause may stop the gyro
    }
    portENTER_CRITICAL(&lock);
    table.mode[id] = mode;
    if (id == PERIPH_IMU) {
        estimator_paused = mode == PERIPH_MODE_OFF;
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
