/* SPDX-License-Identifier: MIT */
// Full system reset sequence (docs/POWER.md "Full reset"). Order and the "never release the motors" rule
// are pinned by hw_logic.c / tests/test_hw_logic.py; this file only maps each step to the hardware call.
#include "hw_reset.h"

#include <string.h>

#include "driver/gpio.h"
#include "esp_sleep.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "esp_wifi.h"
#include "freertos/FreeRTOS.h"
#include "freertos/idf_additions.h"
#include "freertos/task.h"

#include "chassis_sense.h"
#include "motion.h"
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

#define RESET_STACK_BYTES 4096
#define RESET_ACK_DELAY_MS 200
#define RESET_SLEEP_US 100000  // the deep-sleep reset lasts 100 ms

#define RTC_WAKE_MAGIC 0x4F4D5753u  // "OMWS"
RTC_DATA_ATTR static hw_reset_record_t rtc_record;
RTC_DATA_ATTR static uint32_t rtc_reset_count;
RTC_DATA_ATTR static uint32_t rtc_wake_flag;

static TaskHandle_t reset_handle;
volatile int openmbot_hw_recover_variant;

// Boot options against the "silent shield after a CyberPi reboot" incident (docs/POWER.md "Shield recovery"). The
// mBuild UART2 TX is GPIO15, a strapping pin that floats (weak pull-up) while the chip resets and boots.
//   hold:  every restart (also esp_restart() from OTA) first drives GPIO15 high and latches it with gpio_hold_en;
//          the next boot releases the hold only after it set the level high again, before UART2 takes the pin.
//   early: the next boot drives GPIO15 high as its very first action and keeps the line idle for idle_ms before UART2
//          starts, so the shield sees a clean idle line instead of a floating one.
#define OPT_MAGIC 0x4F4D4F50u  // "OMOP"
#define MBUILD_TX_GPIO GPIO_NUM_15
RTC_DATA_ATTR static uint32_t rtc_opt_magic;
RTC_DATA_ATTR static uint8_t rtc_opt_hold, rtc_opt_early;
RTC_DATA_ATTR static uint16_t rtc_opt_idle_ms;

static void tx_drive_high(void) {
    gpio_set_direction(MBUILD_TX_GPIO, GPIO_MODE_OUTPUT);
    gpio_set_level(MBUILD_TX_GPIO, 1);
}

static void tx_hold_for_restart(void) {
    if (rtc_opt_magic == OPT_MAGIC && rtc_opt_hold) {
        tx_drive_high();
        gpio_hold_en(MBUILD_TX_GPIO);
        gpio_deep_sleep_hold_en();
    }
}

void openmbot_hw_early_init(void) {
    if (rtc_opt_magic == OPT_MAGIC) {
        if (rtc_opt_hold || rtc_opt_early) {
            tx_drive_high();  // before the hold is released: the level stays high
        }
        gpio_hold_dis(MBUILD_TX_GPIO);
        gpio_deep_sleep_hold_dis();
        if (rtc_opt_early && rtc_opt_idle_ms > 0) {
            vTaskDelay(pdMS_TO_TICKS(rtc_opt_idle_ms));
        }
    }
    esp_register_shutdown_handler(tx_hold_for_restart);  // runs inside every esp_restart()
}

// Arguments below 0 keep the current value. Stored in RTC memory: survives restarts, not a power cycle.
void openmbot_hw_boot_options(int hold, int early, int idle_ms, int *out) {
    if (rtc_opt_magic != OPT_MAGIC) {
        rtc_opt_magic = OPT_MAGIC;
        rtc_opt_hold = rtc_opt_early = 0;
        rtc_opt_idle_ms = 0;
    }
    if (hold >= 0) rtc_opt_hold = hold != 0;
    if (early >= 0) rtc_opt_early = early != 0;
    if (idle_ms >= 0) rtc_opt_idle_ms = idle_ms > 5000 ? 5000 : (uint16_t)idle_ms;
    out[0] = rtc_opt_hold;
    out[1] = rtc_opt_early;
    out[2] = rtc_opt_idle_ms;
}
static volatile bool running;
static volatile hw_reset_level_t pending_level;
static volatile uint8_t pending_source;
static hw_reset_record_t boot_record;  // the record found at boot (RTC memory is rewritten by the next reset)
static bool boot_record_valid;
static bool woke_from_reset;

static bool step_motors_stop(void) {
    openmbot_motion_disarm(MOTION_REQUESTED_STOP);  // never the release command: it left the motors disengaged
    return openmbot_hw_uart_job(HW_UART_JOB_MOTORS_STOP, 1000);
}

static bool step_radio(void) {
    bool ok = true;
    #if OPENMBOT_GAMEPAD
    openmbot_gamepad_mode_set(false);
    #endif
    // Wi-Fi: a driver that was never started (no /wifi.json) is not an error.
    wifi_mode_t mode;
    if (esp_wifi_get_mode(&mode) == ESP_OK) {
        esp_wifi_disconnect();
        ok = esp_wifi_stop() == ESP_OK;
    }
    return ok;
}

static bool step_restart(void) {
    if (pending_level == HW_RESET_FULL) {
        // Deep sleep with a 100 ms timer wake: the whole digital domain (CPU, I2C/SPI/UART/I2S controllers, Wi-Fi/BT
        // MAC) loses power and every GPIO is released, which is the closest the ESP32 gets to a power cycle. A
        // software restart (esp_restart) keeps the RTC domain and the pad configuration of the RTC GPIOs.
        rtc_wake_flag = RTC_WAKE_MAGIC;
        tx_hold_for_restart();
        if (esp_sleep_enable_timer_wakeup(RESET_SLEEP_US) == ESP_OK) {
            esp_deep_sleep_start();  // does not return
        }
        rtc_wake_flag = 0;
    }
    esp_restart();
    return false;
}

static bool step_run(void *ctx, hw_step_t step) {
    (void)ctx;
    switch (step) {
    case HW_STEP_MOTORS_STOP:
        return step_motors_stop();
    case HW_STEP_MBUILD:
        return openmbot_hw_uart_job(HW_UART_JOB_MBUILD, 3000);
    case HW_STEP_MOTORS_ENGAGE:
        return openmbot_hw_uart_job(HW_UART_JOB_MOTORS_ENGAGE, 1000);
    case HW_STEP_IMU:
        #if OPENMBOT_IMU
        return openmbot_imu_device_reset();
        #else
        return true;
        #endif
    case HW_STEP_EXPANDER_58:
        #if OPENMBOT_BOARD_IO
        return board_io_reset_expanders(1);
        #else
        return true;
        #endif
    case HW_STEP_EXPANDER_5B:
        #if OPENMBOT_BOARD_IO
        return board_io_reset_expanders(2);
        #else
        return true;
        #endif
    case HW_STEP_LCD:
        #if OPENMBOT_BOARD_IO
        return board_io_lcd_reset();
        #else
        return true;
        #endif
    case HW_STEP_AUDIO:
        #if OPENMBOT_AUDIO
        openmbot_audio_release();
        #endif
        return true;
    case HW_STEP_MIC_ADC:
        return openmbot_chassis_sense_kick();
    case HW_STEP_RADIO:
        return step_radio();
    case HW_STEP_RESTART:
        return step_restart();
    default:
        return false;
    }
}

static void step_persist(void *ctx, const hw_reset_record_t *record) {
    (void)ctx;
    rtc_record = *record;
    rtc_record.seq = (uint8_t)rtc_reset_count;
}

static const hw_reset_ops_t ops = {.run = step_run, .persist = step_persist};

static void reset_task(void *arg) {
    (void)arg;
    for (;;) {
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        vTaskDelay(pdMS_TO_TICKS(RESET_ACK_DELAY_MS));
        hw_reset_record_t record;
        hw_reset_execute(&ops, NULL, pending_level, pending_source, &record);
        running = false;  // only reached when the restart step failed
    }
}

void openmbot_hw_start(void) {
    boot_record_valid = rtc_record.magic == HW_RESET_MAGIC;
    if (boot_record_valid) {
        boot_record = rtc_record;
    }
    woke_from_reset = rtc_wake_flag == RTC_WAKE_MAGIC && esp_sleep_get_wakeup_cause() == ESP_SLEEP_WAKEUP_TIMER;
    rtc_wake_flag = 0;
    xTaskCreatePinnedToCore(reset_task, "hw_reset", RESET_STACK_BYTES, NULL, 3, &reset_handle, 1);
    openmbot_chassis_sense_start();
}

bool openmbot_hw_reset_request(hw_reset_level_t level, uint8_t source) {
    if (level != HW_RESET_REBOOT && level != HW_RESET_FULL) {
        return false;
    }
    const openmbot_motion_status_t status = openmbot_motion_status();
    if (status.owner != 0 || status.driving || reset_handle == NULL) {
        return false;  // only while disarmed (same rule as Link REBOOT)
    }
    if (running) {
        return false;
    }
    running = true;
    pending_level = level;
    pending_source = source;
    ++rtc_reset_count;
    xTaskNotifyGive(reset_handle);
    return true;
}

bool openmbot_hw_reset_running(void) {
    return running;
}

bool openmbot_hw_last_reset(hw_reset_record_t *out) {
    if (boot_record_valid) {
        *out = boot_record;
    }
    return boot_record_valid;
}

uint32_t openmbot_hw_reset_count(void) {
    return rtc_reset_count;
}

bool openmbot_hw_reset_woke(void) {
    return woke_from_reset;
}

bool openmbot_hw_reset_request_level(int level) {
    return openmbot_hw_reset_request((hw_reset_level_t)level, HW_SOURCE_MAVLINK);
}

// One reset step on its own (scripts/peripheral_probe.py): same disarmed-only rule, never the restart step.
bool openmbot_hw_run_step(hw_step_t step) {
    if (step == HW_STEP_RESTART || (unsigned)step >= HW_STEP_COUNT || running) {
        return false;
    }
    const openmbot_motion_status_t status = openmbot_motion_status();
    if (status.owner != 0 || status.driving) {
        return false;
    }
    return step_run(NULL, step);
}
