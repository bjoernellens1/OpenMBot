/* SPDX-License-Identifier: MIT */
// Power manager (docs/POWER.md): samples power inputs every 100 ms, calls power_policy_step()
// and applies the decision. No allocation, no float and no logging on the hot path; the battery
// percent conversion uses integer math only, and shared state uses short critical sections.

#include <string.h>

#include "esp_sleep.h"
#ifdef CONFIG_PM_ENABLE
#include "esp_pm.h"
#endif
#include "esp_timer.h"
#include "esp_wifi.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/idf_additions.h"

#include "core_state.h"
#include "events.h"
#include "power.h"
#include "power_policy.h"
#include "native_link.h"
#if OPENMBOT_LINK_TCP
#include "native_ota.h"
#endif
#if OPENMBOT_MAVLINK
#include "native_mavlink.h"
#endif
#if OPENMBOT_MOTION || OPENMBOT_SIM_MOTION
#include "motion.h"
#endif
#if OPENMBOT_GAMEPAD
#include "gamepad.h"
#endif
#if OPENMBOT_IMU
#include "imu.h"
#endif
#if OPENMBOT_HW
#include "hw_reset.h"
#include "power_state.h"
#endif
#include "mbuild.h"
#include "mbuild_frames.h"
#include "quad_color.h"
#include "ultrasonic.h"

#define POWER_TASK_CORE 0
#define POWER_TASK_PRIORITY 2  // below the acquisition task (5): a sleep decision never preempts control
#define POWER_TASK_STACK_BYTES 3072
#define POWER_SAMPLE_PERIOD_MS 100
#define POWER_USB_ACTIVE_MS 3000        // a USB Link frame within this window holds the robot awake
#define POWER_MOTION_ACTIVE_US 2000000  // an IMU wake-on-motion event within 2 s counts as activity
#define POWER_STOP_SETTLE_MS 200        // give the acquisition loop time to send stop frames
#define POWER_DEEP_FRAME_DRAIN_MS 50    // let the DEEP quiesce frames leave the UART before sleeping
#define POWER_STANDBY_SONAR_PERIOD_MS 200  // STANDBY: the ultrasonic push is slowed down (boot: 30 ms)
#define POWER_PM_MAX_MHZ 240
#define POWER_PM_MIN_MHZ 80
#define POWER_BATTERY_EMPTY_MV 3300
#define POWER_BATTERY_FULL_MV 4200

// RTC state that survives deep sleep (docs/POWER.md 8): the check-in host stays 0 (unknown)
// until a host source publishes its address.
#define POWER_RTC_MAGIC 0x4F504D46u  // "OPMF"
RTC_DATA_ATTR static uint32_t rtc_magic;
RTC_DATA_ATTR static uint32_t rtc_deep_sleep_count;
RTC_DATA_ATTR static uint32_t rtc_last_wake_cause;
RTC_DATA_ATTR static uint32_t rtc_checkin_host;

static portMUX_TYPE power_lock = portMUX_INITIALIZER_UNLOCKED;
static power_config_t power_config;
static StaticTask_t power_task_block;
static StackType_t power_task_stack[POWER_TASK_STACK_BYTES / sizeof(StackType_t)];

static volatile power_level_t applied_level = POWER_ACTIVE;
static volatile uint32_t last_change_ms;
static volatile uint32_t wake_cause;
static volatile uint32_t keep_awake_deadline_ms;  // absolute ms, 0 = not set (wrap-safe compare)
static volatile bool checkin_pending;
static volatile bool pm_enabled;
static volatile uint32_t cpu_max_mhz = POWER_PM_MAX_MHZ;
static volatile bool cpu_max_dirty;

static uint32_t power_now_ms(void) {
    return (uint32_t)(esp_timer_get_time() / 1000);
}

static void power_config_snapshot(power_config_t *out) {
    portENTER_CRITICAL(&power_lock);
    *out = power_config;
    portEXIT_CRITICAL(&power_lock);
}

void openmbot_power_config_get(power_config_t *out) {
    power_config_snapshot(out);
}

bool openmbot_power_config_set(power_config_key_t key, uint32_t value) {
    if ((unsigned)key >= (unsigned)POWER_CFG_COUNT) {
        return false;
    }
    portENTER_CRITICAL(&power_lock);
    switch (key) {
        case POWER_CFG_IDLE_AFTER_MS: power_config.idle_after_ms = value; break;
        case POWER_CFG_STANDBY_AFTER_MS: power_config.standby_after_ms = value; break;
        case POWER_CFG_DEEP_AFTER_MS: power_config.deep_after_ms = value; break;
        case POWER_CFG_DEEP_NO_WIFI_AFTER_MS: power_config.deep_no_wifi_after_ms = value; break;
        case POWER_CFG_CHECKIN_INTERVAL_S: power_config.checkin_interval_s = value; break;
        case POWER_CFG_LOW_BATTERY_CHECKIN_S: power_config.low_battery_checkin_s = value; break;
        case POWER_CFG_LOW_BATTERY_PERCENT:
            power_config.low_battery_percent = value > 100 ? 100 : (uint8_t)value;
            break;
        default: break;
    }
    portEXIT_CRITICAL(&power_lock);
    return true;
}

// Mirrors the hard-hold set of power_policy.c so the DEEP path can re-check it right before
// sleeping without exposing the policy static.
static bool power_hard_hold(const power_inputs_t *inputs) {
    return inputs->armed || inputs->driving || inputs->teleop_client || inputs->gamepad_mode ||
           inputs->maintenance || inputs->ota_in_progress || inputs->usb_link_active ||
           inputs->host_keep_awake;
}

static bool power_keep_awake_active(uint32_t now) {
    uint32_t deadline = keep_awake_deadline_ms;
    return deadline != 0 && (int32_t)(now - deadline) < 0;
}

void openmbot_power_keep_awake(uint32_t seconds) {
    keep_awake_deadline_ms = power_now_ms() + seconds * 1000;  // unsigned overflow is wrap-safe
}

// Fresh battery sample in mV -> percent over the 3.3-4.2 V range, integer math; 255 = unknown.
static uint8_t power_battery_percent(int64_t now_us) {
    core_sample_t sample;
    openmbot_core_snapshot(MBUILD_BATTERY, 1, &sample);
    if (sample.result != MBUILD_SAMPLE
            || !openmbot_core_sample_current(MBUILD_BATTERY, &sample, now_us)) {
        return 255;
    }
    int32_t mv = sample.wire_value;
    if (mv <= POWER_BATTERY_EMPTY_MV) {
        return 0;
    }
    if (mv >= POWER_BATTERY_FULL_MV) {
        return 100;
    }
    return (uint8_t)((mv - POWER_BATTERY_EMPTY_MV) * 100 / (POWER_BATTERY_FULL_MV - POWER_BATTERY_EMPTY_MV));
}

static void power_gather(power_inputs_t *inputs) {
    uint32_t now = power_now_ms();
    int64_t now_us = esp_timer_get_time();
    memset(inputs, 0, sizeof(*inputs));
    inputs->now_ms = now;
    inputs->host_keep_awake = power_keep_awake_active(now);
    inputs->battery_percent = power_battery_percent(now_us);
    #if OPENMBOT_HW
    {
        // The power-state model is authoritative (docs/POWER.md "Power state").
        const openmbot_power_state_t model = openmbot_power_state();
        if (model.valid) {
            if (model.result.battery_percent >= 0) {
                inputs->battery_percent = (uint8_t)model.result.battery_percent;
            }
            inputs->battery_critical_ms = model.critical_ms;
            inputs->chassis_off_usb = model.result.op == PS_OP_USB_ONLY_CHASSIS_OFF;
        }
    }
    #endif
    wifi_mode_t wifi_mode = WIFI_MODE_NULL;
    bool wifi_up = false;
    if (esp_wifi_get_mode(&wifi_mode) == ESP_OK) {
        if (wifi_mode == WIFI_MODE_STA || wifi_mode == WIFI_MODE_APSTA) {
            wifi_ap_record_t access_point;
            wifi_up = esp_wifi_sta_get_ap_info(&access_point) == ESP_OK;
        }
        if (!wifi_up && (wifi_mode == WIFI_MODE_AP || wifi_mode == WIFI_MODE_APSTA)) {
            wifi_sta_list_t clients;
            wifi_up = esp_wifi_ap_get_sta_list(&clients) == ESP_OK && clients.num > 0;
        }
    }
    inputs->wifi_connected = wifi_up;
    uint32_t usb_age = openmbot_link_usb_frame_age_ms();
    inputs->usb_link_active = usb_age != UINT32_MAX && usb_age < POWER_USB_ACTIVE_MS;
    inputs->maintenance = openmbot_link_maintenance;
    #if OPENMBOT_MOTION || OPENMBOT_SIM_MOTION
    openmbot_motion_status_t motion = openmbot_motion_status();
    inputs->armed = motion.owner != 0;
    inputs->driving = motion.driving;
    inputs->maintenance = inputs->maintenance || motion.maintenance;
    #endif
    #if OPENMBOT_LINK_TCP
    inputs->teleop_client = openmbot_link_tcp_session_open();
    inputs->ota_in_progress = openmbot_ota_fd() >= 0;
    #endif
    #if OPENMBOT_MAVLINK
    inputs->mavlink_peer = openmbot_mavlink_health().peer;
    #endif
    #if OPENMBOT_GAMEPAD
    inputs->gamepad_mode = openmbot_gamepad_mode_get();
    #endif
    #if OPENMBOT_IMU
    openmbot_imu_t imu = openmbot_imu_read();
    inputs->motion_detected = imu.wom_last_us != 0
        && now_us - imu.wom_last_us < POWER_MOTION_ACTIVE_US;
    #endif
}

// ACTIVE/IDLE/STANDBY: dynamic frequency scaling with light sleep from IDLE on. The locks
// decide when the chip may actually sleep: light sleep always stays enabled in esp_pm_configure
// and ESP_PM_NO_LIGHT_SLEEP locks gate it (UART2/I2C break when the APB clock stops). Without
// CONFIG_PM_ENABLE this is a no-op (nothing logged on the hot path).
static void power_apply_pm(power_level_t level) {
    #ifdef CONFIG_PM_ENABLE
    static esp_pm_lock_handle_t lock_active, lock_idle;
    static bool held_active, held_idle;
    if (lock_active == NULL) {  // created once, on the first level apply
        esp_pm_lock_create(ESP_PM_CPU_FREQ_MAX, 0, "power_active", &lock_active);
        esp_pm_lock_create(ESP_PM_NO_LIGHT_SLEEP, 0, "power_idle", &lock_idle);
    }
    // ACTIVE -> hold both (full speed, no light sleep); IDLE -> DFS allowed but hold only
    // power_idle (no light sleep); STANDBY and DEEP -> hold neither (light sleep allowed).
    if (level == POWER_ACTIVE) {
        if (!held_active) {
            esp_pm_lock_acquire(lock_active);
            held_active = true;
        }
        if (!held_idle) {
            esp_pm_lock_acquire(lock_idle);
            held_idle = true;
        }
    } else if (level == POWER_IDLE) {
        if (held_active) {
            esp_pm_lock_release(lock_active);
            held_active = false;
        }
        if (!held_idle) {
            esp_pm_lock_acquire(lock_idle);
            held_idle = true;
        }
    } else {  // POWER_STANDBY, POWER_DEEP
        if (held_active) {
            esp_pm_lock_release(lock_active);
            held_active = false;
        }
        if (held_idle) {
            esp_pm_lock_release(lock_idle);
            held_idle = false;
        }
    }
    esp_pm_config_t pm = {
        .max_freq_mhz = (int)cpu_max_mhz,
        .min_freq_mhz = (int)(cpu_max_mhz < POWER_PM_MIN_MHZ ? cpu_max_mhz : POWER_PM_MIN_MHZ),
        .light_sleep_enable = true,
    };
    pm_enabled = esp_pm_configure(&pm) == ESP_OK;
    #else
    (void)level;
    #endif
}

// DEEP: safety first (docs/POWER.md 7). Disarm, let the acquisition loop emit its stop frames,
// then re-check every hard hold right before sleeping; a hold that reappeared refuses DEEP.
static void power_enter_deep(uint32_t deep_sleep_s) {
    #if OPENMBOT_MOTION || OPENMBOT_SIM_MOTION
    // motion.h has no POWER stop reason yet; the generic requested stop is used instead.
    openmbot_motion_disarm(MOTION_REQUESTED_STOP);
    #endif
    vTaskDelay(pdMS_TO_TICKS(POWER_STOP_SETTLE_MS));
    power_inputs_t inputs;
    power_gather(&inputs);
    bool pending_verify = false;
    #if OPENMBOT_LINK_TCP
    // A pending-verify OTA slot must be confirmed first (docs/POWER.md 7.4).
    char label[OPENMBOT_OTA_LABEL_MAX + 1];
    openmbot_ota_state(label, &pending_verify);
    #endif
    power_config_t config;
    power_config_snapshot(&config);
    // A critical battery overrides every hold except the OTA verify (protects the cell, docs/POWER.md "Power state").
    const bool critical = config.critical_deep_after_ms != 0 && inputs.battery_critical_ms >= config.critical_deep_after_ms;
    if (critical) {
        inputs.armed = inputs.driving = inputs.teleop_client = inputs.gamepad_mode = inputs.maintenance = false;
        inputs.usb_link_active = inputs.host_keep_awake = false;
    }
    if (power_hard_hold(&inputs) || pending_verify) {
        return;
    }
    openmbot_event_postf(6, "goodbye deep-sleep %lu s", (unsigned long)deep_sleep_s);
    // Quiesce the peripherals before sleeping (docs/POWER.md 7): the wheel motors are NOT released
    // (the shield keeps power across the chip's deep sleep and stayed released after the reboot, so
    // drive requests moved nothing; the acquisition loop's stop frames have already gone out),
    // Silence sonar reports and eye LEDs, put the IMU in low power, and wait for the frames to
    // leave the UART. The quad colour LEDs have no verified off command. The direct writes are
    // needed because the acquisition task cannot run another pass before deep sleep.
    uint8_t frame[MBUILD_FRAME_MAX];
    if (g_ultrasonic.block != 0) {
        mbuild_write_frame(frame, mbuild_frame_report_mode(frame, g_ultrasonic.block,
            MBUILD_TYPE_LED_ULTRASONIC, MBUILD_CMD_ULTRASONIC_REPORT, MBUILD_REPORT_OFF, 0));
        static const uint8_t eyes_off[8] = {0};
        mbuild_write_frame(frame, mbuild_frame_sonar_eyes(frame, g_ultrasonic.block, eyes_off));
    }
    #if OPENMBOT_IMU
    openmbot_imu_set_low_power(true);
    #endif
    // Let both the UART stop frames and the MAVLink goodbye leave before powering down.
    vTaskDelay(pdMS_TO_TICKS(POWER_DEEP_FRAME_DRAIN_MS));
    rtc_magic = POWER_RTC_MAGIC;
    rtc_last_wake_cause = wake_cause;
    ++rtc_deep_sleep_count;
    esp_sleep_enable_timer_wakeup((uint64_t)deep_sleep_s * 1000000ULL);
    esp_deep_sleep_start();  // does not return
}

// STANDBY quiesce: the IMU stays full (estimation needs it); only the ultrasonic push is slowed
// down (report period 200 ms) and the colour-sensor report is switched off. The driver state
// machines send the new report-mode frames on their next acquisition pass.
#if !OPENMBOT_HW
static void power_quiesce_standby(void) {
    ultrasonic_configure(&g_ultrasonic, MBUILD_REPORT_PERIODIC, POWER_STANDBY_SONAR_PERIOD_MS);
    quad_color_configure(&g_quad_color, MBUILD_REPORT_OFF, 0);
}

// Back from STANDBY to IDLE/ACTIVE: the boot report settings are restored (ultrasonic mode 2,
// 30 ms push; colour report periodic).
static void power_resume_from_standby(void) {
    ultrasonic_configure(&g_ultrasonic, MBUILD_REPORT_PERIODIC, ULTRASONIC_DEFAULT_PERIOD_MS);
    quad_color_configure(&g_quad_color, MBUILD_REPORT_PERIODIC, QUAD_COLOR_DEFAULT_PERIOD_MS);
}
#endif

// Pushed mBuild frames (ultrasonic / quad colour report mode with a period below 100 ms) arrive on UART2
// at any time: a frame landing while the chip light-sleeps is lost. mbuild.c keeps its no-light-sleep lock
// while push_active is set; nothing else set it (the TODO there), so the power task derives it from the
// driver state. Slower pushes (STANDBY: 200 ms) are tolerated: the drivers fall back to polling.
void mbuild_set_push_active(bool active);

static void power_update_push_hold(void) {
    const bool sonar = g_ultrasonic.block != 0 && g_ultrasonic.mode != MBUILD_REPORT_OFF
        && g_ultrasonic.period_ms < 100;
    const bool color = g_quad_color.block != 0 && g_quad_color.mode != MBUILD_REPORT_OFF
        && g_quad_color.period_ms < 100;
    mbuild_set_push_active(sonar || color);
}

static void power_task(void *arg) {
    (void)arg;
    power_state_t state;
    power_config_t config;
    uint32_t now = power_now_ms();
    power_state_init(&state, now);
    // Boot: expose the wake cause; a timer wake asks for a check-in (consumed by the separate
    // check-in task) and starts the manager in an IDLE-equivalent policy state.
    wake_cause = (uint32_t)esp_sleep_get_wakeup_cause();
    if (rtc_magic != POWER_RTC_MAGIC) {
        rtc_magic = POWER_RTC_MAGIC;
        rtc_deep_sleep_count = 0;
    }
    bool reset_wake = false;
    #if OPENMBOT_HW
    reset_wake = openmbot_hw_reset_woke();  // the FULL reset sleeps 100 ms on the RTC timer: not a check-in
    #endif
    if (wake_cause == ESP_SLEEP_WAKEUP_TIMER && !reset_wake) {
        checkin_pending = true;
        state.level = POWER_IDLE;
    }
    applied_level = state.level;
    power_apply_pm(state.level);
    for (;;) {
        power_inputs_t inputs;
        power_gather(&inputs);
        power_update_push_hold();
        power_config_snapshot(&config);
        power_decision_t decision = power_policy_step(&state, &config, &inputs);
        if (decision.changed) {
            last_change_ms = inputs.now_ms;
            const power_level_t previous = applied_level;
            applied_level = decision.level;
            if (decision.level == POWER_DEEP) {
                power_enter_deep(decision.deep_sleep_s);
            } else {
                power_apply_pm(decision.level);
                #if !OPENMBOT_HW
                // With OPENMBOT_HW the peripherals task owns the STANDBY sensor policy (peripherals.c).
                if (decision.level == POWER_STANDBY) {
                    power_quiesce_standby();
                } else if (previous == POWER_STANDBY) {
                    power_resume_from_standby();
                }
                #else
                (void)previous;
                #endif
            }
        }
        if (cpu_max_dirty) {
            cpu_max_dirty = false;
            power_apply_pm(applied_level);
        }
        vTaskDelay(pdMS_TO_TICKS(POWER_SAMPLE_PERIOD_MS));
    }
}

bool openmbot_power_set_cpu_max(uint32_t mhz) {
    if (mhz != 80 && mhz != 160 && mhz != 240) {
        return false;
    }
    cpu_max_mhz = mhz;
    cpu_max_dirty = true;
    return true;
}

uint32_t openmbot_power_cpu_max(void) {
    return cpu_max_mhz;
}

void openmbot_power_start(void) {
    power_config_default(&power_config);
    xTaskCreateStaticPinnedToCore(power_task, "core_power", POWER_TASK_STACK_BYTES,
        NULL, POWER_TASK_PRIORITY, power_task_stack, &power_task_block, POWER_TASK_CORE);
}

power_level_t openmbot_power_level(void) {
    return applied_level;
}

uint32_t openmbot_power_last_change_ms(void) {
    return last_change_ms;
}

uint32_t openmbot_power_wake_cause(void) {
    return wake_cause;
}

uint32_t openmbot_power_deep_sleep_count(void) {
    return rtc_deep_sleep_count;
}

bool openmbot_power_checkin_pending(void) {
    return checkin_pending;
}

void openmbot_power_checkin_done(void) {
    checkin_pending = false;
}

bool openmbot_power_pm_enabled(void) {
    return pm_enabled;
}
