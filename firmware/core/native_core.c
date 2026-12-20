/* SPDX-License-Identifier: MIT */

#include <math.h>
#include <stdio.h>
#include <string.h>

#include "driver/uart.h"
#include "esp_heap_caps.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/idf_additions.h"
#include "freertos/task.h"
#include "py/runtime.h"

#include "core_state.h"
#include "debug_gates.h"
#include "native_link.h"
#include "presentation.h"
#if OPENMBOT_LINK_TCP
#include "native_ota.h"
#endif
#if OPENMBOT_POWER
#include "power.h"
#endif
#if OPENMBOT_MAVLINK
#include "native_mavlink.h"
#endif
#include "mbuild.h"
#include "mbuild_frames.h"
#include "drivers.h"
#include "quad_color.h"
#include "shield_motor.h"
#include "ultrasonic.h"
#if OPENMBOT_BOARD_IO
#include "board_io.h"
#endif
#if OPENMBOT_AUDIO
#include "audio.h"
#include "audio_stream.h"
#endif
#if OPENMBOT_SIM_MOTION || OPENMBOT_MOTION
#include "motion.h"
#endif
#if OPENMBOT_ESTIMATION
#include "estimation.h"
#include "imu.h"
#if OPENMBOT_IMU
#include "stuck.h"
#endif
#endif
#if OPENMBOT_SLAM
#include "slam_feed.h"
#endif
#if OPENMBOT_IMPACT_H0
#include "virtual_bumper.h"
#endif
#if OPENMBOT_GAMEPAD
#include "gamepad.h"
#endif
#if OPENMBOT_HISTORY
#include "history.h"
#endif
#if OPENMBOT_EDGE
#include "edge.h"
#endif
#if OPENMBOT_HW
#include "chassis_sense.h"
#include "hw_reset.h"
#include "peripherals.h"
#include "shield_supervisor.h"
#include "power_state.h"
#include "events.h"
#endif

#define ACQUISITION_CORE 0
#define STACK_BYTES 3072

// Shield-side expiry bridge between repeats (shield_motor.h: change + keep-alive); unconfirmed on hardware.
#define MOTOR_SHIELD_MS SHIELD_MOTOR_EXPIRY_MS

// Freshness basis: a sample is current for 2 x period_us after its receipt (motion relies on the
// encoder value, 80 ms). The poll rates live in drivers/mbuild.c (encoders 50 Hz, battery 1 Hz,
// ultrasonic as fast as it answers, at most 40 Hz).
static const struct {
    uint32_t period_us;
} schedule[MBUILD_SENSOR_COUNT] = {
    [MBUILD_BATTERY] = {1000000},
    [MBUILD_LEFT_ENCODER] = {40000},
    [MBUILD_RIGHT_ENCODER] = {40000},
    [MBUILD_SONAR] = {200000},
};

_Static_assert(portNUM_PROCESSORS == 2, "OpenMBot Core requires ESP32 dual-core FreeRTOS");
_Static_assert(configTICK_RATE_HZ >= 100, "UART waits require 10 ms or better resolution");

static portMUX_TYPE snapshot_lock = portMUX_INITIALIZER_UNLOCKED;
static StaticTask_t acquisition_task;
static TaskHandle_t acquisition_handle;
static StackType_t acquisition_stack[STACK_BYTES / sizeof(StackType_t)];
static esp_err_t startup_error;
static int32_t acquisition_core = -1;
static core_sample_t samples[MBUILD_SENSOR_COUNT];
static shield_motor_t motor_driver;

// Module lights: one pending frame per module, latest wins, guarded by snapshot_lock.
enum { LIGHT_SONAR, LIGHT_COLOR, LIGHT_SLOTS };
// Re-enumeration of the chained modules: the acquisition task services one pending
// request from the VM (see core_mbuild_enumerate); 0 idle, 1 pending, 2 done.
static volatile int enum_state;
// Bring-up probe: one raw request, its captured reply bytes (see mbuild_probe).
static struct {
    uint8_t frame[MBUILD_FRAME_MAX];
    size_t length;
    uint32_t window_ms;
    uint8_t reply[128];
    size_t reply_length;
    volatile int state;  // 0 idle, 1 pending, 2 done
} probe;
static struct {
    uint8_t frame[MBUILD_FRAME_MAX];
    uint8_t length;
    bool pending;
} lights[LIGHT_SLOTS];

#if CONFIG_FREERTOS_GENERATE_RUN_TIME_STATS
static struct {
    uint32_t attempts;
    uint32_t misses;
    uint32_t deadline_misses;
    uint32_t partial_reply_deadline_misses;
    uint32_t rx_budget_exhausted;
    uint32_t max_rx_buffered;
    uint32_t max_start_lateness_us;
    uint32_t max_transaction_us;
    uint64_t transaction_us;
} profile;
#endif

#if OPENMBOT_HW
// UART2 jobs posted by the hardware reset task (hw_reset.c) and served here, in the UART2 owner.
static volatile int hw_job;
static volatile bool hw_job_ok;
static volatile uint32_t hw_recover_rx;

// Speed 0 on both ports re-engages the wheel motors; encoder_motor_release (command 21) is never sent: it left
// the motors disengaged after the next boot.
static void hw_motors_engage(void) {
    uint8_t frame[MBUILD_FRAME_MAX];
    mbuild_write_motor(frame, mbuild_frame_encoder_speed(frame, 1, 0.0f));
    mbuild_write_motor(frame, mbuild_frame_encoder_speed(frame, 2, 0.0f));
    shield_motor_init(&motor_driver);
}

static void hw_enumerate_from_scratch(void) {
    mbuild_module_t modules[MBUILD_ENUM_MAX];
    {
        // After 3 failed attempts the shield is silent for real: escalate through the wake-up experiments, one per
        // attempt (idle, break, assign_id, long low, baud sweep) before each enumeration.
        static const uint8_t ladder[] = {MBUILD_RECOVER_IDLE, MBUILD_RECOVER_BREAK, MBUILD_RECOVER_ASSIGN,
            MBUILD_RECOVER_LONG_LOW, MBUILD_RECOVER_BAUD_SWEEP};
        const uint8_t attempts = openmbot_shield_status().attempts;
        if (attempts >= 3) {
            mbuild_recover(ladder[(attempts - 3) % sizeof(ladder)]);
        }
    }
    mbuild_reset_bus();
    mbuild_enumerate(modules, MBUILD_ENUM_MAX);
    openmbot_shield_note_enumeration(mbuild_module_count());
}

static void hw_service_job(void) {
    const int job = hw_job;
    if (job == 0) {
        return;
    }
    bool ok = true;
    uint8_t frame[MBUILD_FRAME_MAX];
    if (job == HW_UART_JOB_MOTORS_STOP) {
        mbuild_write_motor(frame, mbuild_frame_car_stop(frame));
        hw_motors_engage();  // speed 0 per port; the wheels stay engaged
    } else if (job == HW_UART_JOB_MBUILD) {
        hw_enumerate_from_scratch();
        const driver_health_t battery = drivers_get(DRV_BATTERY);
        ok = mbuild_module_count() > 0 || (battery.last_us != 0 && esp_timer_get_time() - battery.last_us < 2500000);
    } else if (job == HW_UART_JOB_MOTORS_ENGAGE) {
        hw_motors_engage();
    } else if (job == HW_UART_JOB_RECOVER) {
        hw_recover_rx = mbuild_recover(openmbot_hw_recover_variant);
    }
    hw_job_ok = ok;
    hw_job = 0;
}

bool openmbot_hw_uart_job(int job, uint32_t timeout_ms) {
    hw_job_ok = false;
    hw_job = job;
    for (uint32_t waited = 0; hw_job != 0 && waited < timeout_ms; waited += 10) {
        vTaskDelay(pdMS_TO_TICKS(10));
    }
    if (hw_job != 0) {
        hw_job = 0;  // not served in time (acquisition task suspended): give up
        return false;
    }
    return hw_job_ok;
}
#endif

static void note_write(driver_id_t id, bool ok, int64_t now_us) {
    if (ok) {
        drivers_note_ok(id, now_us);
    } else {
        drivers_note_error(id);
    }
}

static void acquire(void *arg) {
    ultrasonic_init(&g_ultrasonic);
    quad_color_init(&g_quad_color);
    esp_err_t error = mbuild_init();
    portENTER_CRITICAL(&snapshot_lock);
    startup_error = error;
    acquisition_core = xPortGetCoreID();
    portEXIT_CRITICAL(&snapshot_lock);
    if (error != ESP_OK) {
        vTaskSuspend(NULL);
    }

    #if OPENMBOT_MOTION
    uint8_t frame[MBUILD_FRAME_MAX];
    // Motor-safe startup.
    mbuild_write_motor(frame, mbuild_frame_car_stop(frame));
    // Re-engage both wheel motors at speed 0: a shield left released by an earlier firmware keeps
    // ignoring car_spd_mode frames until it gets a speed command per port.
    mbuild_write_motor(frame, mbuild_frame_encoder_speed(frame, 1, 0.0f));
    mbuild_write_motor(frame, mbuild_frame_encoder_speed(frame, 2, 0.0f));
    shield_motor_init(&motor_driver);
    drivers_set_present(DRV_SHIELD_MOTOR, true, 1, 0);
    #endif
    drivers_set_present(DRV_ENCODERS, true, 1, 0);
    drivers_set_present(DRV_BATTERY, true, 1, 0);
    // Enumerate the chained modules once, before polling starts (under 1 s).
    {
        mbuild_module_t modules[MBUILD_ENUM_MAX];
        mbuild_enumerate(modules, MBUILD_ENUM_MAX);
        #if OPENMBOT_HW
        openmbot_shield_note_enumeration(mbuild_module_count());
        #endif
    }
    uint32_t quad_color_seen = 0;
    uint32_t applied_gates = DEBUG_GATE_ALL;
    for (;;) {
        #if OPENMBOT_HW
        hw_service_job();
        {
            // Shield liveness: retry enumeration with backoff while it is silent or half-powered, and re-engage
            // the motors when it returns (docs/POWER.md "Shield recovery").
            openmbot_power_state_step(esp_timer_get_time());  // power model: getters, battery, chassis, USB
            const shield_action_t action = openmbot_shield_step(esp_timer_get_time());
            if (action == SHIELD_ACT_ENUMERATE) {
                hw_enumerate_from_scratch();
            } else if (action == SHIELD_ACT_REENGAGE) {
                hw_motors_engage();
            }
        }
        #endif
        #if OPENMBOT_MOTION
        {
            // This task owns UART2: motor frames go out between sensor reads.
            float left_rpm = 0.0f, right_rpm = 0.0f;
            bool stop;
            int64_t now_us = esp_timer_get_time();
            bool request = openmbot_motion_wheel_request(&left_rpm, &right_rpm, &stop, now_us);
            // Debug mode: speed frames only while MOTOR_FRAMES is open; stop frames always go out.
            request = request && debug_gate_open(DEBUG_GATE_MOTOR_FRAMES);
            #if OPENMBOT_HISTORY
            openmbot_history_note_wheels(request ? (int32_t)lroundf(left_rpm * 10.0f) : 0,
                request ? (int32_t)lroundf(right_rpm * 10.0f) : 0);
            #endif
            shield_motor_action_t action = shield_motor_decide(&motor_driver, request, left_rpm, right_rpm, stop, now_us);
            if (action == SHIELD_MOTOR_SEND_SPEED) {
                // car_spd_mode_apiece takes body-frame wheel speeds; the shield mirrors port 2.
                size_t length = mbuild_frame_car_speed(frame, left_rpm, right_rpm, MOTOR_SHIELD_MS);
                note_write(DRV_SHIELD_MOTOR, mbuild_write_motor(frame, length), now_us);
            } else if (action == SHIELD_MOTOR_SEND_STOP) {
                size_t length = mbuild_frame_car_stop(frame);
                bool first = mbuild_write_motor(frame, length);
                bool second = mbuild_write_motor(frame, length);
                bool sent = first || second;
                note_write(DRV_SHIELD_MOTOR, sent, now_us);
                if (sent) {
                    shield_motor_stop_sent(&motor_driver);
                }
            }
        }
        #endif
        {
            // Module lights go out between sensor reads, after any motor frame; one per pass.
            uint8_t light[MBUILD_FRAME_MAX];
            size_t light_length = 0;
            portENTER_CRITICAL(&snapshot_lock);
            for (unsigned slot = 0; slot < LIGHT_SLOTS && light_length == 0 && debug_gate_open(DEBUG_GATE_MODULE_LIGHTS); ++slot) {
                if (lights[slot].pending) {
                    light_length = lights[slot].length;
                    memcpy(light, lights[slot].frame, light_length);
                    lights[slot].pending = false;
                }
            }
            portEXIT_CRITICAL(&snapshot_lock);
            if (light_length) {
                mbuild_write_frame(light, light_length);
            }
        }
        {
            // Report-mode configuration / polling requests of the pushing modules, then the
            // frames they pushed since the last pass (drivers/ultrasonic.c, quad_color.c).
            uint8_t driver_frame[MBUILD_FRAME_MAX];
            int64_t driver_now_us = esp_timer_get_time();
            size_t driver_length = debug_gate_open(DEBUG_GATE_ULTRASONIC)
                ? ultrasonic_config_frame(&g_ultrasonic, driver_now_us, driver_frame) : 0;
            if (driver_length) {
                note_write(DRV_ULTRASONIC, mbuild_write_frame(driver_frame, driver_length), driver_now_us);
            }
            driver_length = debug_gate_open(DEBUG_GATE_QUAD_COLOR)
                ? quad_color_next_frame(&g_quad_color, driver_now_us, driver_frame) : 0;
            if (driver_length) {
                note_write(DRV_QUAD_COLOR, mbuild_write_frame(driver_frame, driver_length), driver_now_us);
            }
            if (g_quad_color.sequence != quad_color_seen) {
                quad_color_seen = g_quad_color.sequence;
                drivers_note_ok(DRV_QUAD_COLOR, g_quad_color.receipt_us);
            }
        }
        if (probe.state == 1) {
            probe.reply_length = mbuild_probe(probe.frame, probe.length, probe.reply, sizeof(probe.reply),
                esp_timer_get_time() + (int64_t)probe.window_ms * 1000);
            probe.state = 2;
        }
        static int64_t next_enum_retry_us;
        // Retry while either known module is missing (one found must not stop the search).
        bool modules_missing = mbuild_block_for_type(MBUILD_TYPE_LED_ULTRASONIC) == 0
            || mbuild_block_for_type(MBUILD_TYPE_QUAD_COLOR) == 0;
        #if OPENMBOT_MOTION || OPENMBOT_SIM_MOTION
        modules_missing = modules_missing && !openmbot_motion_status().driving;
        #endif
        modules_missing = modules_missing && debug_gate_open(DEBUG_GATE_MBUILD_ENUM);
        #if OPENMBOT_HW
        // While the shield is silent or half-powered the supervisor owns the (faster) retries.
        modules_missing = modules_missing && openmbot_shield_status().state == SHIELD_OK;
        #endif
        if (enum_state == 1 || (modules_missing && esp_timer_get_time() >= next_enum_retry_us)) {
            // Modules may answer late after a reset; retry discovery every 5 s until found.
            bool requested = enum_state == 1;
            enum_state = 0;
            mbuild_module_t modules[MBUILD_ENUM_MAX];
            mbuild_enumerate(modules, MBUILD_ENUM_MAX);
            #if OPENMBOT_HW
            openmbot_shield_note_enumeration(mbuild_module_count());
            #endif
            // 5 s retries for the first minute after boot, then once a minute (an absent module
            // must not keep pausing acquisition).
            next_enum_retry_us = esp_timer_get_time() + (esp_timer_get_time() < 60000000 ? 5000000 : 60000000);
            if (requested) {
                enum_state = 2;
            }
        }
        // A pushing ultrasonic is not polled: publish its newest reading, no request on the wire.
        int64_t now_us = esp_timer_get_time();
        uint32_t gates = debug_gates_mask();
        bool sonar_pushing = ultrasonic_push_active(&g_ultrasonic, now_us);
        bool sonar_poll_wanted = (gates & DEBUG_GATE_ULTRASONIC) != 0;
        #if OPENMBOT_HW
        sonar_poll_wanted = sonar_poll_wanted && openmbot_sonar_polling_enabled();  // peripheral power: sonar off
        #endif
        mbuild_set_polled(MBUILD_SONAR, !sonar_pushing && sonar_poll_wanted);
        if (gates != applied_gates) {
            // Debug gates: apply the encoder and battery polling slots only when the mask changes.
            applied_gates = gates;
            mbuild_set_polled(MBUILD_LEFT_ENCODER, (gates & DEBUG_GATE_ENCODERS) != 0);
            mbuild_set_polled(MBUILD_RIGHT_ENCODER, (gates & DEBUG_GATE_ENCODERS) != 0);
            mbuild_set_polled(MBUILD_BATTERY, (gates & DEBUG_GATE_BATTERY) != 0);
            mbuild_set_power_polled((gates & DEBUG_GATE_BATTERY) != 0);
        }
        if (sonar_pushing && (gates & DEBUG_GATE_ULTRASONIC)) {
            mbuild_result_t pushed;
            int32_t millimeters;
            int64_t receipt_us, stamp_us;
            if (ultrasonic_take(&g_ultrasonic, &pushed, &millimeters, &receipt_us, &stamp_us)) {
                portENTER_CRITICAL(&snapshot_lock);
                core_sample_t *sample = &samples[MBUILD_SONAR];
                sample->result = pushed;
                sample->wire_value = millimeters;
                sample->receipt_us = receipt_us;
                sample->stamp_us = stamp_us;
                sample->rtt_us = 0;
                ++sample->sequence;
                portEXIT_CRITICAL(&snapshot_lock);
                drivers_note_ok(DRV_ULTRASONIC, receipt_us);
            }
        }

        // Non-blocking: send due requests, consume every received byte, collect finished ones.
        // Waits for the next byte (at most one tick) only when the bus is idle.
        mbuild_completion_t done[MBUILD_COMPLETIONS_MAX];
        size_t finished = mbuild_poll(now_us, g_quad_color.poll_pending && (gates & DEBUG_GATE_QUAD_COLOR) ? 1 : 0, 1, done, MBUILD_COMPLETIONS_MAX);
        bool sonar_updated = false;
        if (gates & DEBUG_GATE_ULTRASONIC) {
            // Publish any pushed sonar frame received inside mbuild_poll() immediately (<50 us vs waiting a tick).
            mbuild_result_t pushed;
            int32_t millimeters;
            int64_t receipt_us, stamp_us;
            if (ultrasonic_take(&g_ultrasonic, &pushed, &millimeters, &receipt_us, &stamp_us)) {
                portENTER_CRITICAL(&snapshot_lock);
                core_sample_t *sample = &samples[MBUILD_SONAR];
                sample->result = pushed;
                sample->wire_value = millimeters;
                sample->receipt_us = receipt_us;
                sample->stamp_us = stamp_us;
                sample->rtt_us = 0;
                ++sample->sequence;
                portEXIT_CRITICAL(&snapshot_lock);
                drivers_note_ok(DRV_ULTRASONIC, receipt_us);
                sonar_updated = true;
            }
        }
        for (size_t i = 0; i < finished; ++i) {
            const mbuild_completion_t *completion = &done[i];
            int64_t end_us = esp_timer_get_time();
            if (completion->result == MBUILD_MISSED) {
                drivers_note_error(drivers_for_sensor(completion->sensor));
            } else {
                drivers_note_ok(drivers_for_sensor(completion->sensor), completion->receipt_us);
            }
            portENTER_CRITICAL(&snapshot_lock);
            core_sample_t *sample = &samples[completion->sensor];
            sample->result = completion->result;
            if (completion->result != MBUILD_MISSED) {
                sample->wire_value = completion->wire_value;
                sample->angle_rad = completion->angle_rad;
                sample->receipt_us = completion->receipt_us;
                sample->stamp_us = completion->stamp_us;
                sample->rtt_us = completion->rtt_us;
                ++sample->sequence;
                if (completion->sensor == MBUILD_SONAR) {
                    sonar_updated = true;
                }
            }
            #if CONFIG_FREERTOS_GENERATE_RUN_TIME_STATS
            ++profile.attempts;
            profile.misses += completion->result == MBUILD_MISSED;
            profile.deadline_misses += completion->result == MBUILD_MISSED;
            uint32_t lateness_us = (uint32_t)(end_us - completion->receipt_us);
            if (lateness_us > profile.max_start_lateness_us) {
                profile.max_start_lateness_us = lateness_us;  // reply-read to publish delay
            }
            #else
            (void)end_us;
            #endif
            portEXIT_CRITICAL(&snapshot_lock);
        }
        #if OPENMBOT_ESTIMATION
        bool notify_est = false;
        for (size_t i = 0; i < finished; ++i) {
            if (done[i].sensor == MBUILD_LEFT_ENCODER || done[i].sensor == MBUILD_RIGHT_ENCODER) {
                notify_est = true;
                break;
            }
        }
        #if OPENMBOT_SLAM
        if (sonar_updated && slam_ctl_enabled()) {
            notify_est = true;
        }
        #else
        (void)sonar_updated;
        #endif
        if (notify_est) {
            openmbot_estimation_notify();  // event-driven estimator; its timeout is the fallback
        }
        #else
        (void)sonar_updated;
        #endif
    }
}

void openmbot_micropython_main(void);
#if OPENMBOT_SIM_RECORDING || OPENMBOT_ESTIMATION
void openmbot_recording_start(void);
#endif
#if OPENMBOT_SIM_ODOMETRY
void openmbot_odometry_start(void);
#endif
#if OPENMBOT_SLAM
#include "slam_task.h"
#endif

void app_main(void) {
    #if OPENMBOT_HW
    openmbot_hw_early_init();  // UART2 TX (GPIO15) idle-high options, before any task touches the bus
    #endif
    startup_error = ESP_ERR_INVALID_STATE;
    acquisition_handle = xTaskCreateStaticPinnedToCore(acquire, "core_acquire", sizeof(acquisition_stack),
        NULL, 5, acquisition_stack, &acquisition_task, ACQUISITION_CORE);
    if (acquisition_handle == NULL) {
        startup_error = ESP_ERR_NO_MEM;
    }
    #if OPENMBOT_SIM_MOTION || OPENMBOT_MOTION
    openmbot_motion_start();
    #endif
    #if OPENMBOT_BOARD_IO
    board_io_start();
    #endif
    #if OPENMBOT_SIM_ODOMETRY
    openmbot_odometry_start();
    #endif
    #if OPENMBOT_IMU
    openmbot_imu_start();
    #endif
    #if OPENMBOT_IMPACT_H0
    openmbot_virtual_bumper_start();
    #endif
    #if OPENMBOT_ESTIMATION
    #if OPENMBOT_SLAM
    openmbot_slam_start();  // opt-in test release: feed and worker exist before the estimator tick, SLAM stays disabled until a signed command
    #endif
    openmbot_estimation_start();
    #endif
    #if OPENMBOT_SIM_RECORDING || OPENMBOT_ESTIMATION
    openmbot_recording_start();
    #endif
    #if OPENMBOT_GAMEPAD
    openmbot_gamepad_start();
    #endif
    #if OPENMBOT_HW
    openmbot_hw_start();  // before the power manager: it asks whether this boot is a reset wake
    #endif
    #if OPENMBOT_POWER
    openmbot_power_start();
    #endif
    #if OPENMBOT_HW
    openmbot_peripherals_start();
    #endif
    openmbot_micropython_main();
}

void openmbot_core_snapshot(mbuild_sensor_t first, size_t count, core_sample_t *output) {
    portENTER_CRITICAL(&snapshot_lock);
    memcpy(output, &samples[first], count * sizeof(*output));
    portEXIT_CRITICAL(&snapshot_lock);
}

// Chassis-aware validity (docs/POWER.md "Stale data"): a reply is current when it is recent AND its source is
// powered. With the chassis off the shield MCU still answers (back-fed from USB) but encoders, sonar and colour are
// frozen data, so they are never current; the battery needs a plausible voltage.
bool openmbot_core_sample_current(mbuild_sensor_t sensor, const core_sample_t *sample, int64_t now_us) {
    if (!sample->receipt_us || now_us - sample->receipt_us >= 2 * schedule[sensor].period_us) {
        return false;
    }
    #if OPENMBOT_HW
    if (sensor == MBUILD_BATTERY) {
        return sample->wire_value >= PS_PLAUSIBLE_MIN_MV && sample->wire_value <= PS_PLAUSIBLE_MAX_MV;
    }
    if (openmbot_power_chassis_off()) {
        return false;
    }
    #endif
    return true;
}

static bool source_unpowered(mbuild_sensor_t sensor) {
    #if OPENMBOT_HW
    return sensor != MBUILD_BATTERY && openmbot_power_chassis_off();
    #else
    (void)sensor;
    return false;
    #endif
}

static mp_obj_t sample_object(mbuild_sensor_t sensor, const core_sample_t *sample, int64_t now_us) {
    bool encoder = sensor == MBUILD_LEFT_ENCODER || sensor == MBUILD_RIGHT_ENCODER;
    bool current = openmbot_core_sample_current(sensor, sample, now_us);
    bool valid = current && sample->result == MBUILD_SAMPLE;
    qstr validity = MP_QSTR_unavailable;
    mp_obj_t value = mp_const_none;
    if (valid) {
        validity = MP_QSTR_fresh;
        if (encoder) {
            value = mp_obj_new_float(sample->angle_rad);
        } else if (sensor == MBUILD_SONAR) {
            value = mp_obj_new_float(sample->wire_value * 0.001f);
        } else {
            value = MP_OBJ_NEW_SMALL_INT(sample->wire_value);
        }
    } else if (sample->receipt_us && !source_unpowered(sensor) && (!current || sample->result == MBUILD_MISSED)) {
        validity = MP_QSTR_stale;
    }
    mp_obj_t fields[] = {
        value,
        sample->receipt_us ? mp_obj_new_int_from_ll(sample->receipt_us) : mp_const_none,
        mp_obj_new_int_from_uint(sample->sequence),
        MP_OBJ_NEW_QSTR(validity),
        valid ? mp_obj_new_int(sample->wire_value) : mp_const_none,
    };
    // Preserve the C1 four-field battery binding.
    return mp_obj_new_tuple(sensor == MBUILD_BATTERY ? 4 : MP_ARRAY_SIZE(fields), fields);
}

static mp_obj_t read_sample(mbuild_sensor_t sensor) {
    core_sample_t sample;
    openmbot_core_snapshot(sensor, 1, &sample);
    return sample_object(sensor, &sample, esp_timer_get_time());
}

static mp_obj_t core_battery(void) {
    return read_sample(MBUILD_BATTERY);
}
static MP_DEFINE_CONST_FUN_OBJ_0(core_battery_obj, core_battery);

static mp_obj_t core_sonar(void) {
    return read_sample(MBUILD_SONAR);
}
static MP_DEFINE_CONST_FUN_OBJ_0(core_sonar_obj, core_sonar);

static mp_obj_t core_encoders(void) {
    core_sample_t wheels[2];
    openmbot_core_snapshot(MBUILD_LEFT_ENCODER, MP_ARRAY_SIZE(wheels), wheels);
    int64_t now_us = esp_timer_get_time();
    mp_obj_t pair[] = {
        sample_object(MBUILD_LEFT_ENCODER, &wheels[0], now_us),
        sample_object(MBUILD_RIGHT_ENCODER, &wheels[1], now_us),
    };
    return mp_obj_new_tuple(MP_ARRAY_SIZE(pair), pair);
}
static MP_DEFINE_CONST_FUN_OBJ_0(core_encoders_obj, core_encoders);

static mp_obj_t queue_light(unsigned slot, const uint8_t *frame, size_t length) {
    portENTER_CRITICAL(&snapshot_lock);
    memcpy(lights[slot].frame, frame, length);
    lights[slot].length = length;
    lights[slot].pending = true;
    portEXIT_CRITICAL(&snapshot_lock);
    return mp_const_true;
}

// Default block: the one mbuild_enumerate found for `type` (0 when nothing was
// found -> block 1). An explicit block argument still wins.
static uint8_t light_block(size_t n_args, const mp_obj_t *args, size_t index, uint16_t type) {
    if (n_args <= index) {
        uint8_t block = mbuild_block_for_type(type);
        return block != 0 ? block : 1;
    }
    mp_int_t block = mp_obj_get_int(args[index]);
    if (block < 1 || block > 127) {
        mp_raise_ValueError(MP_ERROR_TEXT("block 1..127"));
    }
    return (uint8_t)block;
}

// modules() -> {'ultrasonic': block, 'quad_color': block}, only for the types the
// last mbuild_enumerate found.
static mp_obj_t core_modules(void) {
    mp_obj_t dict = mp_obj_new_dict(0);
    uint8_t ultrasonic = mbuild_block_for_type(MBUILD_TYPE_LED_ULTRASONIC);
    uint8_t quad_color = mbuild_block_for_type(MBUILD_TYPE_QUAD_COLOR);
    if (ultrasonic != 0) {
        mp_obj_dict_store(dict, MP_OBJ_NEW_QSTR(MP_QSTR_ultrasonic), mp_obj_new_int(ultrasonic));
    }
    if (quad_color != 0) {
        mp_obj_dict_store(dict, MP_OBJ_NEW_QSTR(MP_QSTR_quad_color), mp_obj_new_int(quad_color));
    }
    return dict;
}
static MP_DEFINE_CONST_FUN_OBJ_0(core_modules_obj, core_modules);

// mbuild_enumerate(): re-run the boot discovery on the acquisition task (it pauses
// sensor polling for up to about 1 s). Refused while motion is armed or while one
// is already running; returns True when the discovery finished.
static mp_obj_t core_mbuild_enumerate(void) {
    #if OPENMBOT_MOTION || OPENMBOT_SIM_MOTION
    if (openmbot_motion_status().owner != 0) {
        mp_raise_ValueError(MP_ERROR_TEXT("motion armed"));
    }
    #endif
    if (enum_state == 1) {
        mp_raise_ValueError(MP_ERROR_TEXT("enumeration already running"));
    }
    enum_state = 1;
    for (int waited = 0; enum_state != 2 && waited < 2000; waited += 10) {
        MP_THREAD_GIL_EXIT();
        vTaskDelay(pdMS_TO_TICKS(10));
        MP_THREAD_GIL_ENTER();
    }
    bool done = enum_state == 2;
    enum_state = 0;
    return mp_obj_new_bool(done);
}
static MP_DEFINE_CONST_FUN_OBJ_0(core_mbuild_enumerate_obj, core_mbuild_enumerate);

// sonar_eyes(levels[, block]): levels is an int for all eight eye channels or a
// sequence of eight ints, each 0..100 on the module's native brightness scale
// (measured: 30 is clearly lit, 0 is off; sent verbatim, no scaling). Default block:
// the discovered ultrasonic block.
static mp_obj_t core_sonar_eyes(size_t n_args, const mp_obj_t *args) {
    uint8_t levels[8];
    mp_int_t values[8];
    if (mp_obj_is_int(args[0])) {
        for (unsigned i = 0; i < 8; ++i) {
            values[i] = mp_obj_get_int(args[0]);
        }
    } else {
        size_t length;
        mp_obj_t *items;
        mp_obj_get_array(args[0], &length, &items);
        if (length != 8) {
            mp_raise_ValueError(MP_ERROR_TEXT("need 8 values"));
        }
        for (unsigned i = 0; i < 8; ++i) {
            values[i] = mp_obj_get_int(items[i]);
        }
    }
    for (unsigned i = 0; i < 8; ++i) {
        if (values[i] < 0 || values[i] > 100) {
            mp_raise_ValueError(MP_ERROR_TEXT("level 0..100"));
        }
        levels[i] = (uint8_t)values[i];
    }
    uint8_t frame[MBUILD_FRAME_MAX];
    size_t length = mbuild_frame_sonar_eyes(frame,
        light_block(n_args, args, 1, MBUILD_TYPE_LED_ULTRASONIC), levels);
    openmbot_presentation_eyes(levels);
    return queue_light(LIGHT_SONAR, frame, length);
}
static MP_DEFINE_CONST_FUN_OBJ_VAR_BETWEEN(core_sonar_eyes_obj, 1, 2, core_sonar_eyes);

// mbuild_raw(frame): queue one complete mBuild frame (F0 .. F7) on the sonar light slot.
// Bring-up aid for probing module commands; sent between sensor reads like the lights.
static mp_obj_t core_mbuild_raw(mp_obj_t frame_obj) {
    mp_buffer_info_t info;
    mp_get_buffer_raise(frame_obj, &info, MP_BUFFER_READ);
    const uint8_t *bytes = info.buf;
    if (info.len < 4 || info.len > MBUILD_FRAME_MAX || bytes[0] != 0xF0 || bytes[info.len - 1] != 0xF7) {
        mp_raise_ValueError(MP_ERROR_TEXT("frame F0..F7, max length"));
    }
    return queue_light(LIGHT_SONAR, bytes, info.len);
}
static MP_DEFINE_CONST_FUN_OBJ_1(core_mbuild_raw_obj, core_mbuild_raw);

#if OPENMBOT_BOARD_IO
// expander_inputs() -> (p0_58, p1_58, p0_5b, p1_5b) AW9523B input ports, or None on a bus error.
static mp_obj_t core_expander_inputs(void) {
    uint8_t values[4];
    bool ok;
    MP_THREAD_GIL_EXIT();
    ok = board_io_expander_inputs(values);
    MP_THREAD_GIL_ENTER();
    if (!ok) {
        return mp_const_none;
    }
    mp_obj_t items[4];
    for (int i = 0; i < 4; ++i) {
        items[i] = MP_OBJ_NEW_SMALL_INT(values[i]);
    }
    return mp_obj_new_tuple(4, items);
}
static MP_DEFINE_CONST_FUN_OBJ_0(core_expander_inputs_obj, core_expander_inputs);

// buttons() -> (held, pressed_edges, released_edges) 8-bit BOARD_BTN_* masks, or None before ready.
// Zero-allocation spinlock read (< 5 us): never blocks on I2C.
static mp_obj_t core_buttons(void) {
    uint8_t held = 0, pressed = 0, released = 0;
    if (!board_io_buttons_poll(&held, &pressed, &released)) {
        return mp_const_none;
    }
    mp_obj_t items[3] = {
        MP_OBJ_NEW_SMALL_INT(held),
        MP_OBJ_NEW_SMALL_INT(pressed),
        MP_OBJ_NEW_SMALL_INT(released),
    };
    return mp_obj_new_tuple(3, items);
}
static MP_DEFINE_CONST_FUN_OBJ_0(core_buttons_obj, core_buttons);

// panel_menu_active(on=None) -> bool: suppresses raw A/B gamepad shortcuts while the LCD menu owns A/B.
static mp_obj_t core_panel_menu_active(size_t n_args, const mp_obj_t *args) {
    if (n_args == 1 && args[0] != mp_const_none) {
        board_io_set_panel_ui_active(mp_obj_is_true(args[0]));
    }
    return mp_obj_new_bool(board_io_panel_ui_active());
}
static MP_DEFINE_CONST_FUN_OBJ_VAR_BETWEEN(core_panel_menu_active_obj, 0, 1, core_panel_menu_active);
#endif

#if OPENMBOT_IMU
// motion_event() -> (count, last_us, axes): debounced wake-on-motion events (imu_wom.h; last_us is the
// esp_timer time of the last one, 0 = none; axes bit0 X, bit1 Y, bit2 Z).
static mp_obj_t core_motion_event(void) {
    openmbot_imu_t imu = openmbot_imu_read();
    mp_obj_t items[3] = {
        mp_obj_new_int_from_uint(imu.wom_count),
        mp_obj_new_int_from_ll(imu.wom_last_us),
        MP_OBJ_NEW_SMALL_INT(imu.wom_axes),
    };
    return mp_obj_new_tuple(3, items);
}
static MP_DEFINE_CONST_FUN_OBJ_0(core_motion_event_obj, core_motion_event);

// wom_threshold(mg=None) -> mg: read, or set (4 mg steps, applied by the IMU task within one cycle).
static mp_obj_t core_wom_threshold(size_t n_args, const mp_obj_t *args) {
    mp_int_t mg = 0;
    if (n_args > 0 && args[0] != mp_const_none) {
        mg = mp_obj_get_int(args[0]);
        if (mg < 1 || mg > 1020) {
            mp_raise_ValueError(MP_ERROR_TEXT("mg 1..1020"));
        }
    }
    return MP_OBJ_NEW_SMALL_INT(openmbot_imu_wom_threshold((int)mg));
}
static MP_DEFINE_CONST_FUN_OBJ_VAR_BETWEEN(core_wom_threshold_obj, 0, 1, core_wom_threshold);

// stuck_policy([grace_ms[, enabled]]) -> (grace_ms, enabled): reaction of the motion authority to a STUCK
// state (docs/STUCK.md). LIFTED always stops at once while enabled; enabled=False reports only.
static mp_obj_t core_stuck_policy(size_t n_args, const mp_obj_t *args) {
    stuck_policy_t p = openmbot_stuck_policy();
    if (n_args > 0) {
        mp_int_t grace = mp_obj_get_int(args[0]);
        if (grace < 200 || grace > 10000) {
            mp_raise_ValueError(MP_ERROR_TEXT("grace_ms must be 200..10000"));
        }
        p.grace_ms = (uint32_t)grace;
    }
    if (n_args > 1) {
        p.enabled = mp_obj_is_true(args[1]);
    }
    openmbot_stuck_policy_set(p.grace_ms, p.enabled);
    p = openmbot_stuck_policy();
    mp_obj_t items[] = {mp_obj_new_int_from_uint(p.grace_ms), mp_obj_new_bool(p.enabled)};
    return mp_obj_new_tuple(2, items);
}
static MP_DEFINE_CONST_FUN_OBJ_VAR_BETWEEN(core_stuck_policy_obj, 0, 2, core_stuck_policy);

// Bring-up IMU register probe. imu_hold(True) pauses the IMU task (no interleaved FIFO reads),
// imu_reg(reg[, n]) reads n registers, imu_reg_write(reg, value) writes one, imu_hold(False)
// resumes and reconfigures the chip.
static mp_obj_t core_imu_hold(mp_obj_t on) {
    bool ok;
    MP_THREAD_GIL_EXIT();
    ok = openmbot_imu_hold(mp_obj_is_true(on));
    MP_THREAD_GIL_ENTER();
    return mp_obj_new_bool(ok);
}
static MP_DEFINE_CONST_FUN_OBJ_1(core_imu_hold_obj, core_imu_hold);

// imu_read_mode([mode]) -> current request: 0 auto (validate bursts at boot, burst only if they validate),
// 1 byte-wise, 2 burst without validation (bring-up probe). The IMU task reconfigures within about a second;
// health()['imu'] shows the mode in use and the per-packet read cost.
static mp_obj_t core_imu_read_mode(size_t n_args, const mp_obj_t *args) {
    mp_int_t mode = n_args > 0 && args[0] != mp_const_none ? mp_obj_get_int(args[0]) : -1;
    if (n_args > 0 && args[0] != mp_const_none && (mode < 0 || mode > 2)) {
        mp_raise_ValueError(MP_ERROR_TEXT("mode 0 auto, 1 byte, 2 burst"));
    }
    return mp_obj_new_int(openmbot_imu_read_mode((int)mode));
}
static MP_DEFINE_CONST_FUN_OBJ_VAR_BETWEEN(core_imu_read_mode_obj, 0, 1, core_imu_read_mode);

// imu_rate([hz]) -> target_hz: query or set IMU ODR (200, 250, 333, 500, 1000 Hz).
// Automatically capped to 200 Hz if burst validation fails (byte-wise I2C safety).
static mp_obj_t core_imu_rate(size_t n_args, const mp_obj_t *args) {
    mp_int_t hz = n_args > 0 && args[0] != mp_const_none ? mp_obj_get_int(args[0]) : 0;
    if (n_args > 0 && args[0] != mp_const_none && !imu_rate_valid((int)hz)) {
        mp_raise_ValueError(MP_ERROR_TEXT("hz must be 200, 250, 333, 500 or 1000"));
    }
    return MP_OBJ_NEW_SMALL_INT(openmbot_imu_set_rate_hz((int)hz));
}
static MP_DEFINE_CONST_FUN_OBJ_VAR_BETWEEN(core_imu_rate_obj, 0, 1, core_imu_rate);

// imu_samples([cursor[, max_n]]) -> (packed_bytes, next_cursor): drain unread high-rate IMU samples
// from the 64-sample ring packed as little-endian <q6h (20 bytes/sample: stamp_us, ax..az, gx..gz).
static uint32_t imu_samples_cursor;
static mp_obj_t core_imu_samples(size_t n_args, const mp_obj_t *args) {
    uint32_t cursor = (n_args > 0 && args[0] != mp_const_none)
        ? (uint32_t)mp_obj_get_int_truncated(args[0]) : imu_samples_cursor;
    mp_int_t max_n = (n_args > 1 && args[1] != mp_const_none) ? mp_obj_get_int(args[1]) : 32;
    if (max_n < 1 || max_n > IMU_SAMPLE_RING_CAP) {
        mp_raise_ValueError(MP_ERROR_TEXT("max_n 1..64"));
    }
    openmbot_imu_sample_t buf[IMU_SAMPLE_RING_CAP];
    const size_t n = openmbot_imu_drain(&cursor, buf, (size_t)max_n);
    if (n_args == 0 || args[0] == mp_const_none) {
        imu_samples_cursor = cursor;
    }
    vstr_t vstr;
    vstr_init_len(&vstr, n * 20u);
    uint8_t *dst = (uint8_t *)vstr.buf;
    for (size_t i = 0; i < n; ++i) {
        memcpy(dst, &buf[i].stamp_us, 8);
        memcpy(dst + 8, &buf[i].ax, 2);
        memcpy(dst + 10, &buf[i].ay, 2);
        memcpy(dst + 12, &buf[i].az, 2);
        memcpy(dst + 14, &buf[i].gx, 2);
        memcpy(dst + 16, &buf[i].gy, 2);
        memcpy(dst + 18, &buf[i].gz, 2);
        dst += 20;
    }
    mp_obj_t items[2] = {
        mp_obj_new_bytes_from_vstr(&vstr),
        mp_obj_new_int_from_uint(cursor),
    };
    return mp_obj_new_tuple(2, items);
}
static MP_DEFINE_CONST_FUN_OBJ_VAR_BETWEEN(core_imu_samples_obj, 0, 2, core_imu_samples);

static mp_obj_t core_imu_reg(size_t n_args, const mp_obj_t *args) {
    mp_int_t reg = mp_obj_get_int(args[0]);
    mp_int_t count = n_args > 1 ? mp_obj_get_int(args[1]) : 1;
    if (reg < 0 || reg > 0x7f || count < 1 || count > 32) {
        mp_raise_ValueError(MP_ERROR_TEXT("reg 0..127, count 1..32"));
    }
    uint8_t out[32];
    if (openmbot_imu_reg_read((uint8_t)reg, out, (size_t)count) != ESP_OK) {
        return mp_const_none;
    }
    return mp_obj_new_bytes(out, (size_t)count);
}
static MP_DEFINE_CONST_FUN_OBJ_VAR_BETWEEN(core_imu_reg_obj, 1, 2, core_imu_reg);

static mp_obj_t core_imu_reg_write(mp_obj_t reg_obj, mp_obj_t value_obj) {
    mp_int_t reg = mp_obj_get_int(reg_obj), value = mp_obj_get_int(value_obj);
    if (reg < 0 || reg > 0x7f || value < 0 || value > 0xff) {
        mp_raise_ValueError(MP_ERROR_TEXT("reg 0..127, value 0..255"));
    }
    return mp_obj_new_bool(openmbot_imu_reg_write((uint8_t)reg, (uint8_t)value) == ESP_OK);
}
static MP_DEFINE_CONST_FUN_OBJ_2(core_imu_reg_write_obj, core_imu_reg_write);
#endif

// mbuild_probe(frame, window_ms=60) -> bytes: send one raw frame from the acquisition task and
// return every byte received within the window (bring-up aid; blocks the caller up to 1 s).
static mp_obj_t core_mbuild_probe(size_t n_args, const mp_obj_t *args) {
    mp_buffer_info_t info;
    mp_get_buffer_raise(args[0], &info, MP_BUFFER_READ);
    mp_int_t window = n_args > 1 ? mp_obj_get_int(args[1]) : 60;
    if (info.len < 4 || info.len > MBUILD_FRAME_MAX || window < 5 || window > 500 || probe.state == 1) {
        mp_raise_ValueError(MP_ERROR_TEXT("frame <= max length, window 5..500 ms"));
    }
    memcpy(probe.frame, info.buf, info.len);
    probe.length = info.len;
    probe.window_ms = (uint32_t)window;
    probe.state = 1;
    for (int waited = 0; probe.state != 2 && waited < 1000; waited += 10) {
        MP_THREAD_GIL_EXIT();
        vTaskDelay(pdMS_TO_TICKS(10));
        MP_THREAD_GIL_ENTER();
    }
    if (probe.state != 2) {
        probe.state = 0;
        return mp_const_none;
    }
    probe.state = 0;
    return mp_obj_new_bytes(probe.reply, probe.reply_length);
}
static MP_DEFINE_CONST_FUN_OBJ_VAR_BETWEEN(core_mbuild_probe_obj, 1, 2, core_mbuild_probe);

// color_light(mode[, block][, model][, rgb]): mode 0..127 for the colour sensor's
// set_light_color (or set_rgb_color when rgb is true). model is 0x6320 (quad) or 0x6311 (dual).
// Default block: the discovered quad colour block.
static mp_obj_t core_color_light(size_t n_args, const mp_obj_t *args) {
    mp_int_t mode = mp_obj_get_int(args[0]);
    if (mode < 0 || mode > 127) {
        mp_raise_ValueError(MP_ERROR_TEXT("mode 0..127"));
    }
    mp_int_t model = n_args > 2 ? mp_obj_get_int(args[2]) : MBUILD_TYPE_QUAD_COLOR;
    if (model != MBUILD_TYPE_QUAD_COLOR && model != MBUILD_TYPE_DUAL_RGB) {
        mp_raise_ValueError(MP_ERROR_TEXT("model 0x6320 or 0x6311"));
    }
    uint8_t frame[MBUILD_FRAME_MAX];
    size_t length = mbuild_frame_color_light(frame,
        light_block(n_args, args, 1, MBUILD_TYPE_QUAD_COLOR), (uint16_t)model,
        (uint8_t)mode, n_args > 3 && mp_obj_is_true(args[3]));
    openmbot_presentation_quad((uint8_t)mode);
    return queue_light(LIGHT_COLOR, frame, length);
}
static MP_DEFINE_CONST_FUN_OBJ_VAR_BETWEEN(core_color_light_obj, 1, 4, core_color_light);

// color_light_brightness(...): scaled set_rgb_color values changed colour in the hardware sweep.
// Keep the entry point so callers get a clear error for the unsupported brightness operation.
static mp_obj_t core_color_light_brightness(size_t n_args, const mp_obj_t *args) {
    (void)n_args;
    (void)args;
    mp_raise_NotImplementedError(MP_ERROR_TEXT("quad colour LED brightness is unsupported; see docs/DRIVERS.md"));
}
static MP_DEFINE_CONST_FUN_OBJ_VAR(core_color_light_brightness_obj, 0, core_color_light_brightness);

// present_screen(tag): the display code calls it after each redraw; the Link telemetry reports the
// redraw counter and the 16-bit content tag (docs/MAVLINK.md).
static mp_obj_t core_present_screen(mp_obj_t tag) {
    openmbot_presentation_screen((uint16_t)mp_obj_get_int(tag));
    return mp_const_none;
}
static MP_DEFINE_CONST_FUN_OBJ_1(core_present_screen_obj, core_present_screen);

// color_light_raw(cmd, value[, block][, model]): exploration aid. Sends one quad-colour
// command with one raw 7-bit BYTE parameter (cmd 16 set_light_color, 17 set_rgb_color, ...)
// and no interpretation; the named color_light() mapping is provisional until mapped on hardware.
static mp_obj_t core_color_light_raw(size_t n_args, const mp_obj_t *args) {
    mp_int_t command = mp_obj_get_int(args[0]);
    mp_int_t value = mp_obj_get_int(args[1]);
    if (command < 0 || command > 127 || value < 0 || value > 127) {
        mp_raise_ValueError(MP_ERROR_TEXT("cmd and value 0..127"));
    }
    mp_int_t model = n_args > 3 ? mp_obj_get_int(args[3]) : MBUILD_TYPE_QUAD_COLOR;
    if (model != MBUILD_TYPE_QUAD_COLOR && model != MBUILD_TYPE_DUAL_RGB) {
        mp_raise_ValueError(MP_ERROR_TEXT("model 0x6320 or 0x6311"));
    }
    uint8_t frame[MBUILD_FRAME_MAX];
    size_t length = mbuild_frame_byte_command(frame, light_block(n_args, args, 2, (uint16_t)model),
        (uint16_t)model, (uint8_t)command, (uint8_t)value);
    return queue_light(LIGHT_COLOR, frame, length);
}
static MP_DEFINE_CONST_FUN_OBJ_VAR_BETWEEN(core_color_light_raw_obj, 2, 4, core_color_light_raw);

// color_sensor() -> (values, receipt_us, sequence, validity): the four raw BYTE values of the
// quad colour sensor's get_color frame (pushed or polled); values are not interpreted yet.
static mp_obj_t core_color_sensor(void) {
    uint8_t values[4];
    int64_t receipt_us;
    uint32_t sequence;
    bool any = quad_color_read(&g_quad_color, values, &receipt_us, &sequence);
    bool unpowered = source_unpowered(MBUILD_SONAR);  // same mBuild chain as the sonar
    bool fresh = any && !unpowered && esp_timer_get_time() - receipt_us < quad_color_fresh_us(&g_quad_color);
    if (unpowered) {
        any = false;  // reported as unavailable, not as the last frozen frame
    }
    mp_obj_t items[4];
    for (unsigned i = 0; i < 4; ++i) {
        items[i] = MP_OBJ_NEW_SMALL_INT(values[i]);
    }
    mp_obj_t fields[] = {
        any ? mp_obj_new_tuple(4, items) : mp_const_none,
        any ? mp_obj_new_int_from_ll(receipt_us) : mp_const_none,
        mp_obj_new_int_from_uint(sequence),
        MP_OBJ_NEW_QSTR(fresh ? MP_QSTR_fresh : any ? MP_QSTR_stale : MP_QSTR_unavailable),
    };
    return mp_obj_new_tuple(MP_ARRAY_SIZE(fields), fields);
}
static MP_DEFINE_CONST_FUN_OBJ_0(core_color_sensor_obj, core_color_sensor);

#if OPENMBOT_EDGE
// edge_policy([enabled[, sensitivity]]) -> {'enabled', 'sensitivity'}: edge / cliff guard (docs/EDGE.md). Sensitivity
// 0 low, 1 normal (default), 2 high. Without arguments it only reports.
static mp_obj_t core_edge_policy(size_t n_args, const mp_obj_t *args) {
    openmbot_edge_health_t e;
    openmbot_edge_health(&e);
    bool enabled = e.enabled;
    int sensitivity = e.sensitivity;
    if (n_args >= 1 && args[0] != mp_const_none) {
        enabled = mp_obj_is_true(args[0]);
    }
    if (n_args >= 2 && args[1] != mp_const_none) {
        sensitivity = mp_obj_get_int(args[1]);
        if (sensitivity < 0 || sensitivity > 2) {
            mp_raise_ValueError(MP_ERROR_TEXT("sensitivity 0..2"));
        }
    }
    if (n_args >= 1) {
        openmbot_edge_set_policy(enabled, (uint8_t)sensitivity);
    }
    mp_obj_t dict = mp_obj_new_dict(0);
    mp_obj_dict_store(dict, MP_OBJ_NEW_QSTR(MP_QSTR_enabled), mp_obj_new_bool(enabled));
    mp_obj_dict_store(dict, MP_OBJ_NEW_QSTR(MP_QSTR_sensitivity), MP_OBJ_NEW_SMALL_INT(sensitivity));
    return dict;
}
static MP_DEFINE_CONST_FUN_OBJ_VAR_BETWEEN(core_edge_policy_obj, 0, 2, core_edge_policy);

// edge_override([ms]): explicit override of the colour-sensor evidence and the forward block for ms (default
// 2000, at most 5000; 0 cancels). Nose-dip and free-fall stops stay active.
static mp_obj_t core_edge_override(size_t n_args, const mp_obj_t *args) {
    const mp_int_t ms = n_args >= 1 ? mp_obj_get_int(args[0]) : 2000;
    openmbot_edge_override(ms < 0 ? 0 : (uint32_t)ms);
    return mp_const_none;
}
static MP_DEFINE_CONST_FUN_OBJ_VAR_BETWEEN(core_edge_override_obj, 0, 1, core_edge_override);
#endif

// report_mode(name, mode[, period_ms]): name 'ultrasonic' or 'quad_color'; mode 0 = polling only,
// 1 = module pushes every period_ms (assumed mode byte, see mbuild_frames.h). Re-sent on the next pass.
static mp_obj_t core_report_mode(size_t n_args, const mp_obj_t *args) {
    const char *name = mp_obj_str_get_str(args[0]);
    mp_int_t mode = mp_obj_get_int(args[1]);
    if (mode < 0 || mode > 127) {
        mp_raise_ValueError(MP_ERROR_TEXT("mode 0..127"));
    }
    mp_int_t period = n_args > 2 ? mp_obj_get_int(args[2]) : 0;
    if (strcmp(name, "ultrasonic") == 0) {
        ultrasonic_configure(&g_ultrasonic, (uint8_t)mode, period > 0 ? (uint32_t)period : g_ultrasonic.period_ms);
    } else if (strcmp(name, "quad_color") == 0) {
        quad_color_configure(&g_quad_color, (uint8_t)mode, period > 0 ? (uint32_t)period : g_quad_color.period_ms);
    } else {
        mp_raise_ValueError(MP_ERROR_TEXT("ultrasonic or quad_color"));
    }
    return mp_const_true;
}
static MP_DEFINE_CONST_FUN_OBJ_VAR_BETWEEN(core_report_mode_obj, 2, 3, core_report_mode);

// drivers() -> {name: {ok, block|addr, errors, rate_hz, last_ms, ...}}: one health row per
// hardware driver (docs/DRIVERS.md). last_ms is the age of the last good event (None = never).
static uint32_t driver_gate_bit(driver_id_t id) {
    switch (id) {
        case DRV_SHIELD_MOTOR: return DEBUG_GATE_MOTOR_FRAMES;
        case DRV_ENCODERS: return DEBUG_GATE_ENCODERS;
        case DRV_ULTRASONIC: return DEBUG_GATE_ULTRASONIC;
        case DRV_QUAD_COLOR: return DEBUG_GATE_QUAD_COLOR;
        case DRV_BATTERY: return DEBUG_GATE_BATTERY;
        case DRV_IMU: return DEBUG_GATE_IMU;
        default: return 0;
    }
}

static void dict_put(mp_obj_t dict, const char *key, mp_obj_t value);

static void store_row(mp_obj_t dict, qstr key, driver_id_t id, int64_t now_us) {
    #define STORE(row, key, value) mp_obj_dict_store(row, MP_OBJ_NEW_QSTR(key), (value))
    driver_health_t health = drivers_get(id);
    mp_obj_t row = mp_obj_new_dict(0);
    STORE(row, MP_QSTR_ok, mp_obj_new_bool(health.ok));
    if (health.addr != 0) {
        STORE(row, MP_QSTR_addr, mp_obj_new_int(health.addr));
    } else {
        STORE(row, MP_QSTR_block, mp_obj_new_int(health.block));
    }
    STORE(row, MP_QSTR_errors, mp_obj_new_int_from_uint(health.errors));
    bool recent = health.last_us != 0 && now_us - health.last_us < 2000000;
    STORE(row, MP_QSTR_rate_hz, mp_obj_new_float(recent ? health.rate_mhz * 0.001f : 0.0f));
    uint32_t gate_bit = driver_gate_bit(id);
    if (gate_bit != 0) {
        STORE(row, MP_QSTR_gated, mp_obj_new_bool(!debug_gate_open(gate_bit)));
    }
    STORE(row, MP_QSTR_last_ms, health.last_us ? mp_obj_new_int_from_ll((now_us - health.last_us) / 1000) : mp_const_none);
    if (id == DRV_ULTRASONIC) {
        STORE(row, MP_QSTR_mode, MP_OBJ_NEW_QSTR(g_ultrasonic.pushing ? MP_QSTR_push : MP_QSTR_poll));
        STORE(row, MP_QSTR_push_rx, mp_obj_new_int_from_uint(g_ultrasonic.push_rx));
        STORE(row, MP_QSTR_fallbacks, mp_obj_new_int_from_uint(g_ultrasonic.fallbacks));
        STORE(row, MP_QSTR_no_echo, mp_obj_new_int_from_uint(g_ultrasonic.no_echo));
    } else if (id == DRV_QUAD_COLOR) {
        STORE(row, MP_QSTR_mode, MP_OBJ_NEW_QSTR(g_quad_color.pushing ? MP_QSTR_push : MP_QSTR_poll));
        STORE(row, MP_QSTR_push_rx, mp_obj_new_int_from_uint(g_quad_color.push_rx));
        STORE(row, MP_QSTR_poll_rx, mp_obj_new_int_from_uint(g_quad_color.poll_rx));
        STORE(row, MP_QSTR_fallbacks, mp_obj_new_int_from_uint(g_quad_color.fallbacks));
        dict_put(row, "report_mode", mp_obj_new_int_from_uint(g_quad_color.mode));  // 1 on change, 2 periodic, 0 off
        dict_put(row, "keepalives", mp_obj_new_int_from_uint(g_quad_color.keepalives));
        dict_put(row, "demotions", mp_obj_new_int_from_uint(g_quad_color.demotions));
    } else if (id == DRV_SHIELD_MOTOR) {
        STORE(row, MP_QSTR_sent_changed, mp_obj_new_int_from_uint(motor_driver.sent_changed));
        STORE(row, MP_QSTR_sent_keepalive, mp_obj_new_int_from_uint(motor_driver.sent_keepalive));
    }
    #undef STORE
    mp_obj_dict_store(dict, MP_OBJ_NEW_QSTR(key), row);
}

static mp_obj_t core_drivers(void) {
    int64_t now_us = esp_timer_get_time();
    #if OPENMBOT_BOARD_IO
    board_io_health_t board = board_io_health();
    drivers_set_present(DRV_LCD_PINS, board.ready, 0, 0x58);
    driver_health_t leds = {.ok = board.ready, .addr = 0x58, .errors = board.i2c_errors,
        .rate_mhz = board.frame_hz * 1000u, .last_us = board.frame_hz ? now_us : 0};
    drivers_publish(DRV_LEDS, &leds);
    #endif
    #if OPENMBOT_IMU
    openmbot_imu_t imu = openmbot_imu_read();
    driver_health_t imu_row = {.ok = imu.ok, .addr = 0x69, .errors = imu.i2c_errors, .events = imu.count,
        .rate_mhz = (uint32_t)(imu.rate_hz * 1000.0f), .last_us = imu.last_us};
    drivers_publish(DRV_IMU, &imu_row);
    #endif
    mp_obj_t dict = mp_obj_new_dict(0);
    store_row(dict, MP_QSTR_shield_motor, DRV_SHIELD_MOTOR, now_us);
    store_row(dict, MP_QSTR_encoders, DRV_ENCODERS, now_us);
    store_row(dict, MP_QSTR_ultrasonic, DRV_ULTRASONIC, now_us);
    store_row(dict, MP_QSTR_quad_color, DRV_QUAD_COLOR, now_us);
    store_row(dict, MP_QSTR_battery, DRV_BATTERY, now_us);
    store_row(dict, MP_QSTR_chain, DRV_CHAIN, now_us);
    store_row(dict, MP_QSTR_leds, DRV_LEDS, now_us);
    store_row(dict, MP_QSTR_lcd_pins, DRV_LCD_PINS, now_us);
    store_row(dict, MP_QSTR_imu, DRV_IMU, now_us);
    #if OPENMBOT_GAMEPAD
    store_row(dict, MP_QSTR_gamepad, DRV_GAMEPAD, now_us);
    #endif
    mbuild_bus_t bus = mbuild_bus();
    mp_obj_t bus_row = mp_obj_new_dict(0);
    #define BUS(key, value) mp_obj_dict_store(bus_row, MP_OBJ_NEW_QSTR(key), mp_obj_new_int_from_uint(value))
    BUS(MP_QSTR_tx_bps, bus.tx_bps);
    BUS(MP_QSTR_rx_bps, bus.rx_bps);
    BUS(MP_QSTR_outstanding, bus.outstanding);
    BUS(MP_QSTR_misses, bus.misses);
    BUS(MP_QSTR_late, bus.late);
    BUS(MP_QSTR_malformed, bus.malformed);
    BUS(MP_QSTR_tx_bytes, bus.tx_bytes);
    BUS(MP_QSTR_rx_bytes, bus.rx_bytes);
    BUS(MP_QSTR_sonar_max_latency_us, bus.max_latency_us[MBUILD_SONAR]);
    BUS(MP_QSTR_encoder_max_latency_us, bus.max_latency_us[MBUILD_LEFT_ENCODER]);
    #undef BUS
    mp_obj_dict_store(dict, MP_OBJ_NEW_QSTR(MP_QSTR_bus), bus_row);
    return dict;
}
static MP_DEFINE_CONST_FUN_OBJ_0(core_drivers_obj, core_drivers);

#if OPENMBOT_GAMEPAD
// gamepad() -> dict of the latest DualShock 4 state, or None while no controller is connected.
static mp_obj_t core_gamepad(void) {
    openmbot_gamepad_t pad;
    if (!openmbot_gamepad_read(&pad)) {
        return mp_const_none;
    }
    mp_obj_t dict = mp_obj_new_dict(0);
    #define STORE(key, value) mp_obj_dict_store(dict, MP_OBJ_NEW_QSTR(key), (value))
    STORE(MP_QSTR_mode, MP_OBJ_NEW_QSTR(pad.mode == 2 ? MP_QSTR_armed : MP_QSTR_disarmed));
    STORE(MP_QSTR_speed_percent, MP_OBJ_NEW_SMALL_INT(pad.speed_percent));
    STORE(MP_QSTR_steering_sticks, MP_OBJ_NEW_SMALL_INT(pad.steering_sticks));
    STORE(MP_QSTR_cue, MP_OBJ_NEW_SMALL_INT(pad.cue));
    const mp_obj_t lightbar_rgb[] = {
        MP_OBJ_NEW_SMALL_INT(pad.lightbar_rgb >> 16),
        MP_OBJ_NEW_SMALL_INT((pad.lightbar_rgb >> 8) & 0xff),
        MP_OBJ_NEW_SMALL_INT(pad.lightbar_rgb & 0xff),
    };
    STORE(MP_QSTR_lightbar_rgb, mp_obj_new_tuple(3, lightbar_rgb));
    STORE(MP_QSTR_buttons, mp_obj_new_int_from_uint(pad.buttons));
    STORE(MP_QSTR_misc, mp_obj_new_int_from_uint(pad.misc));
    STORE(MP_QSTR_dpad, mp_obj_new_int_from_uint(pad.dpad));
    STORE(MP_QSTR_lx, mp_obj_new_int(pad.lx));
    STORE(MP_QSTR_ly, mp_obj_new_int(pad.ly));
    STORE(MP_QSTR_rx, mp_obj_new_int(pad.rx));
    STORE(MP_QSTR_ry, mp_obj_new_int(pad.ry));
    STORE(MP_QSTR_l2, mp_obj_new_int(pad.l2));
    STORE(MP_QSTR_r2, mp_obj_new_int(pad.r2));
    STORE(MP_QSTR_age_ms, mp_obj_new_int_from_uint(pad.age_ms));
    #undef STORE
    return dict;
}
static MP_DEFINE_CONST_FUN_OBJ_0(core_gamepad_obj, core_gamepad);

// gamepad_pair(on): open or close the pairing window (put the controller in pairing mode first).
static mp_obj_t core_gamepad_pair(mp_obj_t on) {
    openmbot_gamepad_pair(mp_obj_is_true(on));
    return mp_const_none;
}
static MP_DEFINE_CONST_FUN_OBJ_1(core_gamepad_pair_obj, core_gamepad_pair);

// gamepad_mode(on=None) -> bool: query, or set, gamepad mode (Bluetooth powered; off by default).
static mp_obj_t core_gamepad_mode(size_t n_args, const mp_obj_t *args) {
    if (n_args > 0 && args[0] != mp_const_none) {
        openmbot_gamepad_mode_set(mp_obj_is_true(args[0]));
        return mp_obj_new_bool(mp_obj_is_true(args[0]));
    }
    return mp_obj_new_bool(openmbot_gamepad_mode_get());
}
static MP_DEFINE_CONST_FUN_OBJ_VAR_BETWEEN(core_gamepad_mode_obj, 0, 1, core_gamepad_mode);

// gamepad_auto_wake(on=None) -> bool: query, or set, periodic BT auto-wake polling (default off).
static mp_obj_t core_gamepad_auto_wake(size_t n_args, const mp_obj_t *args) {
    if (n_args > 0 && args[0] != mp_const_none) {
        openmbot_gamepad_auto_wake_set(mp_obj_is_true(args[0]));
        return mp_obj_new_bool(mp_obj_is_true(args[0]));
    }
    return mp_obj_new_bool(openmbot_gamepad_auto_wake_get());
}
static MP_DEFINE_CONST_FUN_OBJ_VAR_BETWEEN(core_gamepad_auto_wake_obj, 0, 1, core_gamepad_auto_wake);

// gamepad_pairing() -> seconds left in the pairing window, 0 when closed (for the pairing card).
static mp_obj_t core_gamepad_pairing(void) {
    return mp_obj_new_int_from_uint(openmbot_gamepad_pairing_left_s());
}
static MP_DEFINE_CONST_FUN_OBJ_0(core_gamepad_pairing_obj, core_gamepad_pairing);
#endif

#if OPENMBOT_LINK_TCP
// link_tcp_start(port, key[, ota_port[, audio_port]]): 0 or absent leaves Wi-Fi OTA / the speech stream off.
static mp_obj_t core_link_tcp_start(size_t n_args, const mp_obj_t *args) {
    mp_int_t port = mp_obj_get_int(args[0]);
    mp_int_t ota_port = n_args > 2 ? mp_obj_get_int(args[2]) : 0;
    mp_int_t audio_port = n_args > 3 ? mp_obj_get_int(args[3]) : 0;
    if (port < 1 || port > UINT16_MAX || ota_port < 0 || ota_port > UINT16_MAX || ota_port == port
            || audio_port < 0 || audio_port > UINT16_MAX || (audio_port != 0 && (audio_port == port || audio_port == ota_port))) {
        mp_raise_ValueError(MP_ERROR_TEXT("invalid port"));
    }
    mp_buffer_info_t key;
    mp_get_buffer_raise(args[1], &key, MP_BUFFER_READ);
    if (key.len != 32) {
        mp_raise_ValueError(MP_ERROR_TEXT("Link key must be 32 bytes"));
    }
#if OPENMBOT_AUDIO
    openmbot_audio_stream_set_port((uint16_t)audio_port);
#endif
    openmbot_link_tcp_start(port, ota_port, key.buf);
    return mp_const_none;
}
static MP_DEFINE_CONST_FUN_OBJ_VAR_BETWEEN(core_link_tcp_start_obj, 2, 4, core_link_tcp_start);

static mp_obj_t core_ota_state(void) {
    char label[OPENMBOT_OTA_LABEL_MAX + 1];
    bool pending;
    openmbot_ota_state(label, &pending);
    mp_obj_t items[2] = {mp_obj_new_str(label, strlen(label)), mp_obj_new_bool(pending)};
    return mp_obj_new_tuple(2, items);
}
static MP_DEFINE_CONST_FUN_OBJ_0(core_ota_state_obj, core_ota_state);
#endif

#if OPENMBOT_MAVLINK
static mp_obj_t core_mavlink_start(size_t n_args, const mp_obj_t *args) {
    mp_int_t port = n_args > 0 ? mp_obj_get_int(args[0]) : 14550;
    if (port < 1 || port > UINT16_MAX) {
        mp_raise_ValueError(MP_ERROR_TEXT("invalid port"));
    }
    // Optional 32-byte Link key: derives the M3 message-signing key. Without it only stop is accepted.
    uint8_t key[32];
    bool have_key = false;
    if (n_args > 1 && args[1] != mp_const_none) {
        mp_buffer_info_t buffer;
        mp_get_buffer_raise(args[1], &buffer, MP_BUFFER_READ);
        if (buffer.len != sizeof(key)) {
            mp_raise_ValueError(MP_ERROR_TEXT("key must be 32 bytes"));
        }
        memcpy(key, buffer.buf, sizeof(key));
        have_key = true;
    }
    openmbot_mavlink_start(port, have_key ? key : NULL);
    memset(key, 0, sizeof(key));
    return mp_const_none;
}
static MP_DEFINE_CONST_FUN_OBJ_VAR_BETWEEN(core_mavlink_start_obj, 0, 2, core_mavlink_start);
#endif

#if OPENMBOT_POWER
// power_config(**kwargs) -> dict: read, or adjust, the power policy thresholds at runtime
// (idle_after_ms, standby_after_ms, deep_after_ms with 0 disabling deep sleep,
// deep_no_wifi_after_ms, checkin_interval_s, low_battery_checkin_s, low_battery_percent).
static const struct {
    const char *name;
    power_config_key_t key;
} power_config_keys[] = {
    {"idle_after_ms", POWER_CFG_IDLE_AFTER_MS},
    {"standby_after_ms", POWER_CFG_STANDBY_AFTER_MS},
    {"deep_after_ms", POWER_CFG_DEEP_AFTER_MS},
    {"deep_no_wifi_after_ms", POWER_CFG_DEEP_NO_WIFI_AFTER_MS},
    {"checkin_interval_s", POWER_CFG_CHECKIN_INTERVAL_S},
    {"low_battery_checkin_s", POWER_CFG_LOW_BATTERY_CHECKIN_S},
    {"low_battery_percent", POWER_CFG_LOW_BATTERY_PERCENT},
};

static mp_obj_t power_config_dict(void) {
    power_config_t config;
    openmbot_power_config_get(&config);
    mp_obj_t dict = mp_obj_new_dict(0);
    const uint32_t values[POWER_CFG_COUNT] = {
        config.idle_after_ms, config.standby_after_ms, config.deep_after_ms,
        config.deep_no_wifi_after_ms, config.checkin_interval_s,
        config.low_battery_checkin_s, config.low_battery_percent,
    };
    for (unsigned i = 0; i < POWER_CFG_COUNT; ++i) {
        mp_obj_dict_store(dict, mp_obj_new_str(power_config_keys[i].name,
            strlen(power_config_keys[i].name)), mp_obj_new_int_from_uint(values[i]));
    }
    return dict;
}

static mp_obj_t core_power_config(size_t n_args, const mp_obj_t *args, mp_map_t *kw_args) {
    (void)n_args;
    (void)args;
    for (mp_map_elem_t *slot = kw_args->table, *end = slot + kw_args->alloc; slot < end; ++slot) {
        if (slot->key == MP_OBJ_NULL) {
            continue;
        }
        const char *name = mp_obj_str_get_str(slot->key);
        mp_int_t value = mp_obj_get_int(slot->value);
        if (value < 0 || value > (mp_int_t)UINT32_MAX) {
            mp_raise_ValueError(MP_ERROR_TEXT("power config value 0..4294967295"));
        }
        bool known = false;
        for (unsigned i = 0; i < POWER_CFG_COUNT; ++i) {
            if (strcmp(name, power_config_keys[i].name) == 0) {
                known = openmbot_power_config_set(power_config_keys[i].key, (uint32_t)value);
                break;
            }
        }
        if (!known) {
            mp_raise_ValueError(MP_ERROR_TEXT("unknown power config key"));
        }
    }
    return power_config_dict();
}
static MP_DEFINE_CONST_FUN_OBJ_KW(core_power_config_obj, 0, core_power_config);

// power_level() -> 'active' | 'idle' | 'standby' | 'deep'.
static mp_obj_t core_power_level(void) {
    const char *name = power_level_name(openmbot_power_level());
    return mp_obj_new_str(name, strlen(name));
}
static MP_DEFINE_CONST_FUN_OBJ_0(core_power_level_obj, core_power_level);

// power_keep_awake(seconds): hard-hold the robot awake until the deadline expires.
static mp_obj_t core_power_keep_awake(mp_obj_t seconds_obj) {
    mp_int_t seconds = mp_obj_get_int(seconds_obj);
    if (seconds < 0 || seconds > 3600) {
        mp_raise_ValueError(MP_ERROR_TEXT("seconds 0..3600"));
    }
    openmbot_power_keep_awake((uint32_t)seconds);
    return mp_const_true;
}
static MP_DEFINE_CONST_FUN_OBJ_1(core_power_keep_awake_obj, core_power_keep_awake);

// power_checkin_pending() -> bool: the last boot woke on the RTC timer and the check-in task
// has not answered it yet.
static mp_obj_t core_power_checkin_pending(void) {
    return mp_obj_new_bool(openmbot_power_checkin_pending());
}
static MP_DEFINE_CONST_FUN_OBJ_0(core_power_checkin_pending_obj, core_power_checkin_pending);
#endif

// Memory metric and event ring (events.h, docs/MEMORY.md, docs/STATUS.md): health()['mem'], health()['errors'],
// native_core.mem(), native_core.errors(), native_core.event(severity, text).
static mp_obj_t mem_dict(void) {
    const openmbot_mem_t mem = openmbot_mem_snapshot();
    mp_obj_t dict = mp_obj_new_dict(0);
    mp_obj_dict_store(dict, MP_OBJ_NEW_QSTR(MP_QSTR_internal_free), mp_obj_new_int_from_uint(mem.internal_free));
    mp_obj_dict_store(dict, MP_OBJ_NEW_QSTR(MP_QSTR_internal_largest), mp_obj_new_int_from_uint(mem.internal_largest));
    mp_obj_dict_store(dict, MP_OBJ_NEW_QSTR(MP_QSTR_internal_min), mp_obj_new_int_from_uint(mem.internal_min));
    mp_obj_dict_store(dict, MP_OBJ_NEW_QSTR(MP_QSTR_psram_free), mp_obj_new_int_from_uint(mem.psram_free));
    mp_obj_dict_store(dict, MP_OBJ_NEW_QSTR(MP_QSTR_psram_largest), mp_obj_new_int_from_uint(mem.psram_largest));
    #if OPENMBOT_GAMEPAD
    mp_obj_dict_store(dict, MP_OBJ_NEW_QSTR(MP_QSTR_bt_released), mp_obj_new_bool(openmbot_gamepad_bt_released()));
    #endif
    return dict;
}

static mp_obj_t core_mem(void) {
    return mem_dict();
}
static MP_DEFINE_CONST_FUN_OBJ_0(core_mem_obj, core_mem);

// errors() -> [(ms, severity, text), ...]: the last 8 errors and warnings, oldest first.
static mp_obj_t errors_list(void) {
    ev_entry_t entries[EV_PROBLEMS_MAX];
    const unsigned count = openmbot_event_problems(entries, EV_PROBLEMS_MAX);
    mp_obj_t list = mp_obj_new_list(0, NULL);
    for (unsigned i = 0; i < count; ++i) {
        mp_obj_t item[3] = {mp_obj_new_int_from_uint(entries[i].ms), MP_OBJ_NEW_SMALL_INT(entries[i].severity),
            mp_obj_new_str(entries[i].text, strlen(entries[i].text))};
        mp_obj_list_append(list, mp_obj_new_tuple(3, item));
    }
    return list;
}

static mp_obj_t core_errors(void) {
    return errors_list();
}
static MP_DEFINE_CONST_FUN_OBJ_0(core_errors_obj, core_errors);

// event(severity, text): post to the ring and send as STATUSTEXT. Severity 3 error, 4 warning, 6 info.
static mp_obj_t core_event(mp_obj_t severity, mp_obj_t text) {
    size_t length;
    const char *chars = mp_obj_str_get_data(text, &length);
    char buffer[EV_TEXT_BYTES];
    length = length < sizeof(buffer) - 1 ? length : sizeof(buffer) - 1;
    memcpy(buffer, chars, length);
    buffer[length] = '\0';
    openmbot_event_post((uint8_t)mp_obj_get_int(severity), buffer);
    return mp_const_none;
}
static MP_DEFINE_CONST_FUN_OBJ_2(core_event_obj, core_event);

#if OPENMBOT_HW
// ---- hardware reset, shield state and peripheral power (docs/POWER.md) ----
static void dict_put(mp_obj_t dict, const char *key, mp_obj_t value) {
    mp_obj_dict_store(dict, mp_obj_new_str(key, strlen(key)), value);
}

static mp_obj_t str_obj(const char *text) {
    return mp_obj_new_str(text, strlen(text));
}

static const char *const hw_result_names[] = {"not_run", "ok", "failed", "skipped"};
static const char *const periph_state_names[] = {"off", "on", "reduced", "unknown"};
static const char *const periph_mode_names[] = {"auto", "on", "off"};

// system_reset(level=3) -> bool: 1 = disarm and restart, 3 = reset every peripheral that has a reset, then a
// 100 ms deep-sleep wake. Starts 200 ms later; False while armed or driving or when a reset already runs.
static mp_obj_t core_system_reset(size_t n_args, const mp_obj_t *args) {
    mp_int_t level = n_args > 0 ? mp_obj_get_int(args[0]) : HW_RESET_FULL;
    if (level != HW_RESET_REBOOT && level != HW_RESET_FULL) {
        mp_raise_ValueError(MP_ERROR_TEXT("level is 1 or 3"));
    }
    return mp_obj_new_bool(openmbot_hw_reset_request((hw_reset_level_t)level, HW_SOURCE_PYTHON));
}
static MP_DEFINE_CONST_FUN_OBJ_VAR_BETWEEN(core_system_reset_obj, 0, 1, core_system_reset);

// last_reset() -> dict | None: the reset that ended the previous boot, with the result of every step.
static mp_obj_t hw_last_reset_dict(void) {
    hw_reset_record_t record;
    if (!openmbot_hw_last_reset(&record)) {
        return mp_const_none;
    }
    mp_obj_t dict = mp_obj_new_dict(0);
    mp_obj_t steps = mp_obj_new_dict(0);
    for (unsigned step = 0; step < HW_STEP_COUNT; ++step) {
        const unsigned result = record.result[step] < 4 ? record.result[step] : 0;
        dict_put(steps, hw_step_name((hw_step_t)step), str_obj(hw_result_names[result]));
    }
    dict_put(dict, "level", MP_OBJ_NEW_SMALL_INT(record.level));
    dict_put(dict, "seq", MP_OBJ_NEW_SMALL_INT(record.seq));
    dict_put(dict, "source", MP_OBJ_NEW_SMALL_INT(record.source));
    dict_put(dict, "finished", mp_obj_new_bool(record.finished));
    dict_put(dict, "ok_mask", mp_obj_new_int_from_uint(hw_reset_mask(&record, HW_RES_OK)));
    dict_put(dict, "failed_mask", mp_obj_new_int_from_uint(hw_reset_mask(&record, HW_RES_FAILED)));
    dict_put(dict, "woke", mp_obj_new_bool(openmbot_hw_reset_woke()));
    dict_put(dict, "steps", steps);
    return dict;
}
static mp_obj_t core_last_reset(void) {
    return hw_last_reset_dict();
}
static MP_DEFINE_CONST_FUN_OBJ_0(core_last_reset_obj, core_last_reset);

static mp_obj_t hw_shield_dict(void) {
    const shield_status_t shield = openmbot_shield_status();
    mp_obj_t dict = mp_obj_new_dict(0);
    dict_put(dict, "state", str_obj(shield_state_name(shield.state)));
    dict_put(dict, "needs_power_cycle", mp_obj_new_bool(shield.needs_power_cycle));
    dict_put(dict, "attempts", MP_OBJ_NEW_SMALL_INT(shield.attempts));
    dict_put(dict, "since_ms", mp_obj_new_int_from_uint(shield.since_ms));
    dict_put(dict, "recoveries", mp_obj_new_int_from_uint(shield.recoveries));
    dict_put(dict, "reply_age_ms", shield.reply_age_ms == UINT32_MAX ? mp_const_none
        : mp_obj_new_int_from_uint(shield.reply_age_ms));
    dict_put(dict, "battery_constant_ms", mp_obj_new_int_from_uint(shield.battery_constant_ms));
    dict_put(dict, "chassis_mv", shield.chassis_mv < 0 ? mp_const_none : mp_obj_new_int(shield.chassis_mv));
    dict_put(dict, "chassis_used", mp_obj_new_bool(shield.chassis_used));
    if (shield.needs_power_cycle) {
        dict_put(dict, "instruction", str_obj(SHIELD_POWER_CYCLE_TEXT));
    }
    return dict;
}

static mp_obj_t getter_obj(int16_t value) {
    return value < 0 ? mp_const_none : MP_OBJ_NEW_SMALL_INT(value);
}
static mp_obj_t age_obj(uint32_t age_ms) {
    return age_ms == UINT32_MAX ? mp_const_none : mp_obj_new_int_from_uint(age_ms);
}
// The power-state model (power_state.h) as a dict; health()['power_state'] and power_state() return it.
static mp_obj_t power_state_dict(void) {
    const openmbot_power_state_t p = openmbot_power_state();
    const ps_result_t *r = &p.result;
    mp_obj_t dict = mp_obj_new_dict(0);
    dict_put(dict, "valid", mp_obj_new_bool(p.valid));
    dict_put(dict, "operating_state", str_obj(ps_op_name(r->op)));
    dict_put(dict, "operating_state_code", MP_OBJ_NEW_SMALL_INT(r->op));
    dict_put(dict, "supply", str_obj(ps_supply_name(r->supply)));
    dict_put(dict, "chassis", str_obj(ps_chassis_name(r->chassis)));
    dict_put(dict, "chassis_conflict", mp_obj_new_bool(r->chassis_conflict));
    dict_put(dict, "usb", str_obj(ps_usb_name(r->usb)));
    dict_put(dict, "battery_mv", r->battery_mv < 0 ? mp_const_none : mp_obj_new_int(r->battery_mv));
    dict_put(dict, "battery_percent", r->battery_percent < 0 ? mp_const_none : MP_OBJ_NEW_SMALL_INT(r->battery_percent));
    dict_put(dict, "battery_level", str_obj(ps_level_name(r->level)));
    dict_put(dict, "trend_mv_min", r->trend_valid ? mp_obj_new_int(r->trend_mv_min) : mp_const_none);
    dict_put(dict, "evidence", mp_obj_new_int_from_uint(r->evidence));
    dict_put(dict, "conflicts", mp_obj_new_int_from_uint(r->conflicts));
    dict_put(dict, "confidence", MP_OBJ_NEW_SMALL_INT(r->confidence));
    dict_put(dict, "since_ms", mp_obj_new_int_from_uint(p.since_ms));
    dict_put(dict, "changes", mp_obj_new_int_from_uint(p.changes));
    dict_put(dict, "critical_ms", mp_obj_new_int_from_uint(p.critical_ms));
    dict_put(dict, "motion_block", str_obj(ps_motion_block(r) == PS_MOTION_CHASSIS_OFF ? "chassis_off"
        : ps_motion_block(r) == PS_MOTION_BATTERY_CRITICAL ? "battery_critical" : "none"));
    // Raw signals as the model saw them (meaning of 119/120/121/123 is unconfirmed): value and age in ms.
    static const char *const raw_names[MBUILD_POWER_GETTERS] = {"g117", "g118", "g119", "g120", "g121", "g123"};
    mp_obj_t raw = mp_obj_new_dict(0);
    dict_put(raw, "g113_mv", p.battery_raw_mv < 0 ? mp_const_none : mp_obj_new_int(p.battery_raw_mv));
    dict_put(raw, "g113_age_ms", age_obj(p.battery_age_ms));
    for (unsigned i = 0; i < MBUILD_POWER_GETTERS; ++i) {
        dict_put(raw, raw_names[i], getter_obj(p.getter[i]));
        char key[12];
        snprintf(key, sizeof(key), "%s_age_ms", raw_names[i]);
        dict_put(raw, key, age_obj(p.getter_age_ms[i]));
    }
    mp_obj_t g123[3];
    for (unsigned i = 0; i < 3; ++i) {
        g123[i] = MP_OBJ_NEW_SMALL_INT(p.getter123[i]);
    }
    dict_put(raw, "g123_bytes", mp_obj_new_tuple(3, g123));
    dict_put(raw, "chassis_mv", p.chassis_mv < 0 ? mp_const_none : mp_obj_new_int(p.chassis_mv));
    dict_put(raw, "usb_link_age_ms", age_obj(p.usb_link_age_ms));
    dict_put(dict, "raw", raw);
    return dict;
}
static mp_obj_t core_power_state(void) {
    return power_state_dict();
}
static MP_DEFINE_CONST_FUN_OBJ_0(core_power_state_obj, core_power_state);

static mp_obj_t core_shield_state(void) {
    return hw_shield_dict();
}
static MP_DEFINE_CONST_FUN_OBJ_0(core_shield_state_obj, core_shield_state);

// chassis_sense(pin=-1, threshold_mv=-1, high_is_on=-1, use=-1) -> dict: the chassis-rail ADC sense; arguments
// below 0 keep the current setting. `use` makes the shield classifier trust it (default off: unconfirmed).
static mp_obj_t core_chassis_sense(size_t n_args, const mp_obj_t *args) {
    int values[4] = {-1, -1, -1, -1};
    for (size_t i = 0; i < n_args && i < 4; ++i) {
        values[i] = mp_obj_get_int(args[i]);
    }
    if (!openmbot_chassis_sense_config(values[0], values[1], values[2], values[3])) {
        mp_raise_ValueError(MP_ERROR_TEXT("pin is not an ADC1 pin"));
    }
    const chassis_sense_t sense = openmbot_chassis_sense();
    mp_obj_t dict = mp_obj_new_dict(0);
    dict_put(dict, "pin", MP_OBJ_NEW_SMALL_INT(sense.pin));
    dict_put(dict, "raw", sense.raw < 0 ? mp_const_none : MP_OBJ_NEW_SMALL_INT(sense.raw));
    dict_put(dict, "mv", sense.mv < 0 ? mp_const_none : MP_OBJ_NEW_SMALL_INT(sense.mv));
    dict_put(dict, "valid", mp_obj_new_bool(sense.valid));
    dict_put(dict, "threshold_mv", MP_OBJ_NEW_SMALL_INT(sense.threshold_mv));
    dict_put(dict, "high_is_on", mp_obj_new_bool(sense.high_is_on));
    dict_put(dict, "use", mp_obj_new_bool(sense.use));
    dict_put(dict, "samples", mp_obj_new_int_from_uint(sense.samples));
    dict_put(dict, "errors", mp_obj_new_int_from_uint(sense.errors));
    return dict;
}
static MP_DEFINE_CONST_FUN_OBJ_VAR_BETWEEN(core_chassis_sense_obj, 0, 4, core_chassis_sense);

static periph_id_t periph_arg(mp_obj_t name) {
    const int id = periph_id_from_name(mp_obj_str_get_str(name));
    if (id < 0) {
        mp_raise_ValueError(MP_ERROR_TEXT("unknown peripheral"));
    }
    return (periph_id_t)id;
}

static mp_obj_t periph_entry(const peripherals_snapshot_t *snap, int id) {
    mp_obj_t entry = mp_obj_new_dict(0);
    dict_put(entry, "mode", str_obj(periph_mode_names[snap->mode[id]]));
    dict_put(entry, "want", str_obj(periph_state_names[snap->want[id] <= PERIPH_UNKNOWN ? snap->want[id] : PERIPH_UNKNOWN]));
    dict_put(entry, "actual", str_obj(periph_state_names[snap->actual[id] <= PERIPH_UNKNOWN ? snap->actual[id] : PERIPH_UNKNOWN]));
    return entry;
}

// peripherals() -> {name: {mode, want, actual}, 'cpu_mhz': n, ...}: every peripheral's real state.
static mp_obj_t hw_peripherals_dict(void) {
    const peripherals_snapshot_t snap = openmbot_peripherals_snapshot();
    mp_obj_t dict = mp_obj_new_dict(0);
    for (int id = 0; id < PERIPH_COUNT; ++id) {
        dict_put(dict, periph_name((periph_id_t)id), periph_entry(&snap, id));
    }
    dict_put(dict, "cpu_mhz", MP_OBJ_NEW_SMALL_INT(snap.cpu_mhz));
    dict_put(dict, "cpu_max_mhz", MP_OBJ_NEW_SMALL_INT(snap.cpu_max_mhz));
    dict_put(dict, "estimator_paused", mp_obj_new_bool(snap.estimator_paused));
    return dict;
}
static mp_obj_t core_peripherals(void) {
    return hw_peripherals_dict();
}
static MP_DEFINE_CONST_FUN_OBJ_0(core_peripherals_obj, core_peripherals);

// peripheral(name, mode=None, value=0, force=False) -> dict: 'auto' follows the power manager, 'on' / 'off'
// override it. value = CPU ceiling in MHz for 'cpu'. imu 'off' (gyro standby) needs force=True: it pauses the
// always-on estimator's gyro. Without a mode it only reads the peripheral.
static mp_obj_t core_peripheral(size_t n_args, const mp_obj_t *args) {
    const periph_id_t id = periph_arg(args[0]);
    if (n_args > 1 && args[1] != mp_const_none) {
        const char *text = mp_obj_str_get_str(args[1]);
        int mode = -1;
        for (int i = 0; i < 3; ++i) {
            if (strcmp(text, periph_mode_names[i]) == 0) {
                mode = i;
            }
        }
        if (mode < 0) {
            mp_raise_ValueError(MP_ERROR_TEXT("mode is 'auto', 'on' or 'off'"));
        }
        const uint32_t value = n_args > 2 ? (uint32_t)mp_obj_get_int(args[2]) : 0;
        const bool force = n_args > 3 && mp_obj_is_true(args[3]);
        const periph_set_result_t result = openmbot_peripheral_set(id, (periph_mode_t)mode, value, force);
        if (result == PERIPH_SET_NEEDS_FORCE) {
            mp_raise_ValueError(MP_ERROR_TEXT("imu off pauses the estimator gyro: pass force=True"));
        }
        if (result != PERIPH_SET_OK) {
            mp_raise_ValueError(MP_ERROR_TEXT("bad peripheral value"));
        }
    }
    const peripherals_snapshot_t snap = openmbot_peripherals_snapshot();
    return periph_entry(&snap, id);
}
static MP_DEFINE_CONST_FUN_OBJ_VAR_BETWEEN(core_peripheral_obj, 1, 4, core_peripheral);

// peripheral_report(name, state): a MicroPython-owned peripheral (lcd_panel) reports 0 off, 1 on, 2 reduced.
static mp_obj_t core_peripheral_report(mp_obj_t name, mp_obj_t state) {
    const mp_int_t value = mp_obj_get_int(state);
    openmbot_peripheral_report(periph_arg(name), value >= 0 && value <= 2 ? (periph_state_t)value : PERIPH_UNKNOWN);
    return mp_const_none;
}
static MP_DEFINE_CONST_FUN_OBJ_2(core_peripheral_report_obj, core_peripheral_report);

// hw_step(name) -> bool: one step of the full reset on its own (docs/POWER.md), never 'restart'; False while armed.
static mp_obj_t core_hw_step(mp_obj_t name_obj) {
    const char *name = mp_obj_str_get_str(name_obj);
    for (unsigned step = 0; step < HW_STEP_COUNT; ++step) {
        if (strcmp(name, hw_step_name((hw_step_t)step)) == 0) {
            return mp_obj_new_bool(openmbot_hw_run_step((hw_step_t)step));
        }
    }
    mp_raise_ValueError(MP_ERROR_TEXT("unknown reset step"));
}
static MP_DEFINE_CONST_FUN_OBJ_1(core_hw_step_obj, core_hw_step);

#if OPENMBOT_BOARD_IO
// aw_probe(level) -> bool: power-switch search. Drives the unused expander pin 0x5B P1_7 (0 / 1) or releases it (-1).
static mp_obj_t core_aw_probe(mp_obj_t level) {
    return mp_obj_new_bool(board_io_pin_probe((int)mp_obj_get_int(level)));
}
static MP_DEFINE_CONST_FUN_OBJ_1(core_aw_probe_obj, core_aw_probe);
#endif

// boot_options(hold=-1, early=-1, idle_ms=-1) -> dict: RTC-stored variants against the silent shield after a reboot
// (GPIO15 = mBuild UART2 TX): hold = drive it high and latch it before every restart, early = drive it high first
// thing at boot and keep the line idle idle_ms (<= 5000) before UART2 starts. Takes effect at the next restart.
static mp_obj_t core_boot_options(size_t n_args, const mp_obj_t *args) {
    int values[3] = {-1, -1, -1};
    for (size_t i = 0; i < n_args && i < 3; ++i) {
        values[i] = (int)mp_obj_get_int(args[i]);
    }
    int out[3];
    openmbot_hw_boot_options(values[0], values[1], values[2], out);
    mp_obj_t dict = mp_obj_new_dict(0);
    dict_put(dict, "hold", mp_obj_new_bool(out[0]));
    dict_put(dict, "early", mp_obj_new_bool(out[1]));
    dict_put(dict, "idle_ms", MP_OBJ_NEW_SMALL_INT(out[2]));
    return dict;
}
static MP_DEFINE_CONST_FUN_OBJ_VAR_BETWEEN(core_boot_options_obj, 0, 3, core_boot_options);

// mbuild_recover(variant) -> dict: wake-up experiments for a silent shield (0 plain, 1 baud sweep, 2 break, 3 long
// low, 4 assign_id, 5 idle); rx = bytes that came back to query_version on blocks 0..3, per_baud for the sweep.
static mp_obj_t core_mbuild_recover(mp_obj_t variant_obj) {
    mp_int_t variant = mp_obj_get_int(variant_obj);
    if (variant < 0 || variant >= MBUILD_RECOVER_COUNT) {
        mp_raise_ValueError(MP_ERROR_TEXT("variant 0..5"));
    }
    openmbot_hw_recover_variant = (int)variant;
    hw_recover_rx = 0;
    const bool done = openmbot_hw_uart_job(HW_UART_JOB_RECOVER, 6000);
    mp_obj_t dict = mp_obj_new_dict(0);
    dict_put(dict, "variant", MP_OBJ_NEW_SMALL_INT(variant));
    dict_put(dict, "done", mp_obj_new_bool(done));
    dict_put(dict, "rx", mp_obj_new_int_from_uint(hw_recover_rx));
    const uint32_t *per_baud = mbuild_recover_baud_rx();
    mp_obj_t items[MBUILD_RECOVER_BAUDS];
    for (int i = 0; i < MBUILD_RECOVER_BAUDS; ++i) {
        items[i] = mp_obj_new_int_from_uint(per_baud[i]);
    }
    dict_put(dict, "per_baud", mp_obj_new_tuple(MBUILD_RECOVER_BAUDS, items));
    return dict;
}
static MP_DEFINE_CONST_FUN_OBJ_1(core_mbuild_recover_obj, core_mbuild_recover);

static mp_obj_t core_lcd_panel_request(void) {
    return mp_obj_new_bool(openmbot_lcd_panel_awake_wanted());
}
static MP_DEFINE_CONST_FUN_OBJ_0(core_lcd_panel_request_obj, core_lcd_panel_request);
#endif

#if CONFIG_FREERTOS_GENERATE_RUN_TIME_STATS
static uint32_t task_runtime(TaskHandle_t task) {
    TaskStatus_t status;
    vTaskGetInfo(task, &status, pdFALSE, eRunning);
    return status.ulRunTimeCounter;
}
#endif

#if OPENMBOT_HW
extern mp_obj_t openmbot_selftest_health_dict(void);  // selftest.c
#endif

static mp_obj_t core_health(void) {
    portENTER_CRITICAL(&snapshot_lock);
    esp_err_t error = startup_error;
    int32_t core = acquisition_core;
    #if CONFIG_FREERTOS_GENERATE_RUN_TIME_STATS
    __typeof__(profile) health = profile;
    #endif
    portEXIT_CRITICAL(&snapshot_lock);

    mp_obj_t dict = mp_obj_new_dict(0);
    #define STORE(key, value) mp_obj_dict_store(dict, MP_OBJ_NEW_QSTR(key), (value))
    #define UINT(key, value) STORE(key, mp_obj_new_int_from_uint(value))
    UINT(MP_QSTR_startup_error, error);
    {
        // Encoder polling over the last full second (drivers/mbuild_schedule.h): target 50 Hz per wheel.
        const mbuild_bus_t bus = mbuild_bus();
        mp_obj_t row = mp_obj_new_dict(0);
        dict_put(row, "rate_hz", mp_obj_new_float((bus.enc_rate_mhz[0] + bus.enc_rate_mhz[1]) * 0.001f));
        dict_put(row, "left_hz", mp_obj_new_float(bus.enc_rate_mhz[0] * 0.001f));
        dict_put(row, "right_hz", mp_obj_new_float(bus.enc_rate_mhz[1] * 0.001f));
        dict_put(row, "mean_latency_us", mp_obj_new_int_from_uint(bus.enc_mean_latency_us));
        dict_put(row, "max_latency_us", mp_obj_new_int_from_uint(bus.enc_window_max_latency_us));
        dict_put(row, "max_lag_us", mp_obj_new_int_from_uint(bus.enc_window_max_lag_us));
        dict_put(row, "sent", mp_obj_new_int_from_uint(bus.enc_window_sent));
        dict_put(row, "misses", mp_obj_new_int_from_uint(bus.enc_window_misses));
        dict_put(row, "max_lag_total_us", mp_obj_new_int_from_uint(bus.enc_max_lag_us));
        STORE(MP_QSTR_encoders, row);
    }
    #if OPENMBOT_HW
    dict_put(dict, "post", openmbot_selftest_health_dict());  // power-on self-test record (docs/SELFTEST.md)
    #endif
    STORE(MP_QSTR_debug_mode, mp_obj_new_bool(debug_mode_active()));
    UINT(MP_QSTR_debug_gates_open, debug_gates_mask());
    STORE(MP_QSTR_acquisition_core, MP_OBJ_NEW_SMALL_INT(core));
    UINT(MP_QSTR_vm_core, xPortGetCoreID());
    openmbot_link_health_t link = openmbot_link_health();
    UINT(MP_QSTR_link_rx_high_water, link.rx_high_water);
    UINT(MP_QSTR_link_rx_drops, link.rx_drops);
    UINT(MP_QSTR_link_tx_drops, link.tx_drops);
    UINT(MP_QSTR_link_wakeups, link.wakeups);
    UINT(MP_QSTR_tick_rate_hz, configTICK_RATE_HZ);
    #if OPENMBOT_ESTIMATION
    {
        openmbot_estimation_stats_t est = openmbot_estimation_stats();
        UINT(MP_QSTR_est_pair_age_us_max, est.pair_age_max_us);
        UINT(MP_QSTR_est_pair_age_us_mean, est.pair_age_mean_us);
        UINT(MP_QSTR_est_imu_age_us_max, est.imu_age_max_us);
        UINT(MP_QSTR_est_wakeups, est.wakeups);
    }
    #endif
    #if CONFIG_FREERTOS_GENERATE_RUN_TIME_STATS
    {
        static const char *const names[] = {"core_est", "core_acquire", "core_imu", "board_io", "mavlink",
            "link_tcp", "core_link", "core_control", "core_record", "mp_task", "IDLE0", "IDLE1"};
        TaskStatus_t states[24];
        const UBaseType_t count = uxTaskGetSystemState(states, MP_ARRAY_SIZE(states), NULL);
        mp_obj_t cpu = mp_obj_new_dict(MP_ARRAY_SIZE(names));
        for (UBaseType_t i = 0; i < count; ++i) {
            for (size_t n = 0; n < MP_ARRAY_SIZE(names); ++n) {
                if (strcmp(states[i].pcTaskName, names[n]) == 0) {
                    mp_obj_dict_store(cpu, mp_obj_new_str(names[n], strlen(names[n])),
                        mp_obj_new_int_from_uint(states[i].ulRunTimeCounter));
                }
            }
        }
        STORE(MP_QSTR_task_cpu_us, cpu);
    }
    #endif
    #if OPENMBOT_LINK_TCP
    openmbot_link_tcp_health_t tcp = openmbot_link_tcp_health();
    UINT(MP_QSTR_link_tcp_connections, tcp.connections);
    UINT(MP_QSTR_link_tcp_auth_failures, tcp.auth_failures);
    UINT(MP_QSTR_link_tcp_link_lost, tcp.link_lost);
    UINT(MP_QSTR_link_tcp_stack_free, openmbot_link_tcp_stack_free());
    #endif
    #if OPENMBOT_MAVLINK
    openmbot_mavlink_health_t mav = openmbot_mavlink_health();
    UINT(MP_QSTR_mavlink_tx, mav.tx);
    UINT(MP_QSTR_mavlink_rx, mav.rx);
    STORE(MP_QSTR_mavlink_peer, mp_obj_new_bool(mav.peer));
    UINT(MP_QSTR_mavlink_stack_free, mav.stack_free);
    STORE(MP_QSTR_mavlink_rate_profile, mp_obj_new_str(mav.bt_profile ? "bt" : "full", mav.bt_profile ? 2 : 4));
    #endif
    #if CONFIG_FREERTOS_GENERATE_RUN_TIME_STATS
    STORE(MP_QSTR_uptime_us, mp_obj_new_int_from_ll(esp_timer_get_time()));
    UINT(MP_QSTR_attempts, health.attempts);
    UINT(MP_QSTR_misses, health.misses);
    UINT(MP_QSTR_deadline_misses, health.deadline_misses);
    UINT(MP_QSTR_partial_reply_deadline_misses, health.partial_reply_deadline_misses);
    UINT(MP_QSTR_rx_budget_exhausted, health.rx_budget_exhausted);
    UINT(MP_QSTR_max_rx_buffered, health.max_rx_buffered);
    UINT(MP_QSTR_max_start_lateness_us, health.max_start_lateness_us);
    UINT(MP_QSTR_max_transaction_us, health.max_transaction_us);
    STORE(MP_QSTR_transaction_us, mp_obj_new_int_from_ull(health.transaction_us));
    UINT(MP_QSTR_min_internal_heap_bytes, heap_caps_get_minimum_free_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT));
    UINT(MP_QSTR_min_psram_heap_bytes, heap_caps_get_minimum_free_size(MALLOC_CAP_SPIRAM));
    UINT(MP_QSTR_idle0_us, task_runtime(xTaskGetIdleTaskHandleForCore(0)));
    UINT(MP_QSTR_idle1_us, task_runtime(xTaskGetIdleTaskHandleForCore(1)));
    if (error == ESP_OK) {
        UINT(MP_QSTR_acquisition_cpu_us, task_runtime(acquisition_handle));
        UINT(MP_QSTR_min_acquisition_stack_bytes, uxTaskGetStackHighWaterMark(acquisition_handle));
    }
    #if OPENMBOT_SIM_ODOMETRY
    TaskHandle_t odometry_handle = xTaskGetHandle("core_odom");
    if (odometry_handle != NULL) {
        UINT(MP_QSTR_odometry_cpu_us, task_runtime(odometry_handle));
        UINT(MP_QSTR_min_odometry_stack_bytes, uxTaskGetStackHighWaterMark(odometry_handle));
    }
    #endif
    #endif
    #if OPENMBOT_BOARD_IO
    board_io_health_t board = board_io_health();
    UINT(MP_QSTR_board_io_frame_hz, board.frame_hz);
    UINT(MP_QSTR_board_io_i2c_errors, board.i2c_errors);
    UINT(MP_QSTR_board_io_max_slot_us, board.max_slot_us);
    UINT(MP_QSTR_board_io_late, board.late);
    #endif
    #if OPENMBOT_IMU
    openmbot_imu_t imu = openmbot_imu_read();
    openmbot_fusion_t fusion = openmbot_fusion_read();
    STORE(MP_QSTR_imu_ok, mp_obj_new_bool(imu.ok));
    UINT(MP_QSTR_imu_who_am_i, imu.who_am_i);
    {
        // health()['motion']['stuck']: stuck / lifted detector (docs/STUCK.md)
        const openmbot_stuck_t st = openmbot_stuck_read();
        const stuck_policy_t policy = openmbot_stuck_policy();
        mp_obj_t row = mp_obj_new_dict(0);
        dict_put(row, "stuck", str_obj(stuck_state_name(st.state)));
        dict_put(row, "evidence", mp_obj_new_int_from_uint(st.evidence));
        dict_put(row, "conf", mp_obj_new_float(st.conf));
        dict_put(row, "lift_conf", mp_obj_new_float(st.lift_conf));
        dict_put(row, "transitions", mp_obj_new_int_from_uint(st.transitions));
        dict_put(row, "grace_ms", mp_obj_new_int_from_uint(policy.grace_ms));
        dict_put(row, "reaction", mp_obj_new_bool(policy.enabled));
        dict_put(dict, "motion", row);
    }
    #if OPENMBOT_MOTION || OPENMBOT_SIM_MOTION
    {
        uint32_t counts[16];
        openmbot_motion_stop_counts(counts);
        mp_obj_t items[16];
        for (int i = 0; i < 16; ++i) {
            items[i] = mp_obj_new_int_from_uint(counts[i]);
        }
        STORE(MP_QSTR_stop_counts, mp_obj_new_tuple(16, items));
    }
    #endif
    {
        static const char *const read_mode_names[] = {"auto", "byte", "burst"};
        mp_obj_t row = mp_obj_new_dict(0);
        dict_put(row, "read_mode", str_obj(imu.burst ? "burst" : "byte"));
        dict_put(row, "requested", str_obj(read_mode_names[imu.read_mode_req <= 2 ? imu.read_mode_req : 0]));
        dict_put(row, "burst", mp_obj_new_bool(imu.burst));
        dict_put(row, "burst_packets", mp_obj_new_int_from_uint(imu.burst_packets));
        dict_put(row, "check", str_obj(imu.burst_verdict == 1 ? "pass" : imu.burst_verdict == 2 ? "fail" : "pending"));
        dict_put(row, "check_reason", mp_obj_new_int_from_uint(imu.burst_reason));
        dict_put(row, "check_pairs", mp_obj_new_int_from_uint(imu.burst_pairs));
        dict_put(row, "step_accel", mp_obj_new_int(imu.burst_max_accel_step));
        dict_put(row, "step_gyro", mp_obj_new_int(imu.burst_max_gyro_step));
        dict_put(row, "step_temp", mp_obj_new_int(imu.burst_max_temp_step));
        dict_put(row, "read_us", mp_obj_new_int_from_uint(imu.read_us));        // per 14-byte packet (esp_timer)
        dict_put(row, "read_us_max", mp_obj_new_int_from_uint(imu.read_us_max));
        dict_put(row, "guard_trips", mp_obj_new_int_from_uint(imu.burst_guard_trips));
        dict_put(row, "rate_hz", mp_obj_new_float(imu.rate_hz));
        dict_put(row, "target_hz", mp_obj_new_int_from_uint(imu.target_hz));
        dict_put(row, "active_hz", mp_obj_new_int_from_uint(imu.active_hz));
        dict_put(row, "dlpf", mp_obj_new_int_from_uint(imu.dlpf));
        dict_put(row, "poll_ms", mp_obj_new_int_from_uint(imu.poll_ms));
        dict_put(row, "ring_seq", mp_obj_new_int_from_uint(imu.ring_seq));
        dict_put(row, "fifo", mp_obj_new_bool(imu.mode == 1));  // FIFO mode active (else 100 Hz register polling)
        dict_put(row, "fifo_count", mp_obj_new_int_from_uint(imu.fifo_count_max));  // high-water, bytes of 1024
        dict_put(row, "fifo_stage", mp_obj_new_int_from_uint(imu.fifo_stage));  // 0 ok; else where bring-up ended
        dict_put(row, "fifo_stage_count", mp_obj_new_int_from_uint(imu.fifo_stage_count));
        dict_put(row, "fifo_attempts", mp_obj_new_int_from_uint(imu.fifo_attempts));
        dict_put(row, "fifo_retries", mp_obj_new_int_from_uint(imu.fifo_retries));
        STORE(MP_QSTR_imu, row);
    }
    UINT(MP_QSTR_imu_mode, imu.mode);
    UINT(MP_QSTR_imu_fifo_overflows, imu.fifo_overflows);
    UINT(MP_QSTR_imu_fifo_misaligned, imu.fifo_misaligned);
    UINT(MP_QSTR_imu_i2c_errors, imu.i2c_errors);
    UINT(MP_QSTR_imu_gyro_config, imu.gyro_cfg);
    STORE(MP_QSTR_imu_rate_hz, mp_obj_new_float(imu.rate_hz));
    STORE(MP_QSTR_imu_odr_hz_est, mp_obj_new_float(imu.period_ns > 0 ? 1e9f / (float)imu.period_ns : 0.0f));
    UINT(MP_QSTR_imu_stamp_jitter_us, imu.stamp_jitter_us);
    UINT(MP_QSTR_imu_wom_count, imu.wom_count);
    STORE(MP_QSTR_imu_wom_last_ms_ago, imu.wom_last_us ? mp_obj_new_int_from_ll((esp_timer_get_time() - imu.wom_last_us) / 1000) : mp_const_none);
    STORE(MP_QSTR_gyro_bias, mp_obj_new_float(fusion.bias_rps * 57.29577951308232f));
    STORE(MP_QSTR_gyro_bias_valid, mp_obj_new_bool(fusion.bias_valid));
    STORE(MP_QSTR_stationary, mp_obj_new_bool(fusion.stationary));
    #endif
    #if OPENMBOT_GAMEPAD
    openmbot_gamepad_health_t pad = openmbot_gamepad_health();
    STORE(MP_QSTR_gamepad_connected, mp_obj_new_bool(pad.connected));
    STORE(MP_QSTR_gamepad_mode, mp_obj_new_bool(pad.mode));
    STORE(MP_QSTR_gamepad_powered, mp_obj_new_bool(pad.powered));
    STORE(MP_QSTR_gamepad_rate_hz, mp_obj_new_float(pad.rate_hz));
    STORE(MP_QSTR_gamepad_report_hz, mp_obj_new_float(pad.rate_hz));
    STORE(MP_QSTR_gamepad_sniff, mp_obj_new_bool(pad.sniff));
    {
        static const char *const coex_names[] = {"wifi", "balance", "bt"};
        const char *cname = coex_names[pad.coex_mode <= 2 ? pad.coex_mode : 0];
        STORE(MP_QSTR_gamepad_coex, mp_obj_new_str(cname, strlen(cname)));
    }
    UINT(MP_QSTR_gamepad_drops, pad.drops);
    {
        static const char *const names[] = {"off", "page_scan", "pairing"};
        const char *name = names[pad.scan_state <= GAMEPAD_SCAN_PAIRING ? pad.scan_state : 0];
        STORE(MP_QSTR_gamepad_scan_state, mp_obj_new_str(name, strlen(name)));
    }
    UINT(MP_QSTR_gamepad_pairing_left_s, pad.pairing_left_s);
    UINT(MP_QSTR_gamepad_radio_changes, pad.radio_changes);
    UINT(MP_QSTR_gamepad_idle_s, pad.idle_s);
    STORE(MP_QSTR_gamepad_reboot_needed, mp_obj_new_bool(openmbot_gamepad_reboot_needed()));
    STORE(MP_QSTR_gamepad_auto_wake, mp_obj_new_bool(pad.auto_wake));
    STORE(MP_QSTR_gamepad_poll_listening, mp_obj_new_bool(pad.poll_listening));
    UINT(MP_QSTR_gamepad_poll_cycles, pad.poll_cycles);
    #endif
    #if OPENMBOT_POWER
    STORE(MP_QSTR_power_level, MP_OBJ_NEW_SMALL_INT(openmbot_power_level()));
    UINT(MP_QSTR_power_last_change_ms, openmbot_power_last_change_ms());
    UINT(MP_QSTR_wake_cause, openmbot_power_wake_cause());
    UINT(MP_QSTR_deep_sleep_count, openmbot_power_deep_sleep_count());
    STORE(MP_QSTR_power_pm_enabled, mp_obj_new_bool(openmbot_power_pm_enabled()));
    #endif
    #if OPENMBOT_HW
    // Reset record, shield state and every peripheral's real state in one place (docs/POWER.md).
    {
        mp_obj_t hw = mp_obj_new_dict(0);
        dict_put(hw, "shield", hw_shield_dict());
        dict_put(hw, "last_reset", hw_last_reset_dict());
        dict_put(hw, "reset_count", mp_obj_new_int_from_uint(openmbot_hw_reset_count()));
        dict_put(hw, "peripherals", hw_peripherals_dict());
        STORE(MP_QSTR_hw, hw);
        STORE(MP_QSTR_power_state, power_state_dict());
    }
    #endif
    #if OPENMBOT_AUDIO
    {
        // Speaker data pin in use (saved pin applied), I2S error and the last remote test's outcome (docs/AUDIO.md).
        mp_obj_t audio = mp_obj_new_dict(0);
        dict_put(audio, "dout", mp_obj_new_int(openmbot_audio_dout()));
        dict_put(audio, "error", mp_obj_new_int(openmbot_audio_last_error()));
        dict_put(audio, "test", mp_obj_new_int(openmbot_audio_test_result()));
        STORE(MP_QSTR_audio, audio);
    }
    #endif
    #if OPENMBOT_EDGE
    {
        // health()['motion']['edge']: the edge guard (docs/EDGE.md).
        openmbot_edge_health_t e;
        openmbot_edge_health(&e);
        mp_obj_t edge = mp_obj_new_dict(0);
        dict_put(edge, "enabled", mp_obj_new_bool(e.enabled));
        dict_put(edge, "sensitivity", MP_OBJ_NEW_SMALL_INT(e.sensitivity));
        dict_put(edge, "armed", mp_obj_new_bool(e.armed));
        dict_put(edge, "blocked", mp_obj_new_bool(e.blocked));
        dict_put(edge, "color_ok", mp_obj_new_bool(e.color_ok));
        dict_put(edge, "override", mp_obj_new_bool(e.override_active));
        dict_put(edge, "pre", mp_obj_new_int_from_uint(e.n_pre));
        dict_put(edge, "at", mp_obj_new_int_from_uint(e.n_at));
        dict_put(edge, "fall", mp_obj_new_int_from_uint(e.n_fall));
        dict_put(edge, "last", MP_OBJ_NEW_SMALL_INT(e.last_event));  // 0 none, 1 pre, 2 at, 3 fall
        const int64_t age_us = e.last_event_us != 0 ? esp_timer_get_time() - e.last_event_us : -1;
        dict_put(edge, "last_age_ms", age_us < 0 ? mp_const_none : mp_obj_new_int_from_ll(age_us / 1000));
        mp_obj_t base[4];
        for (int i = 0; i < 4; ++i) {
            base[i] = MP_OBJ_NEW_SMALL_INT(e.base[i]);
        }
        dict_put(edge, "baseline", mp_obj_new_tuple(4, base));
        mp_obj_t motion = mp_obj_new_dict(0);
        dict_put(motion, "edge", edge);
        STORE(MP_QSTR_motion, motion);
    }
    #endif
    STORE(MP_QSTR_mem, mem_dict());
    STORE(MP_QSTR_errors, errors_list());
    #undef UINT
    #undef STORE
    return dict;
}
static MP_DEFINE_CONST_FUN_OBJ_0(core_health_obj, core_health);

#if OPENMBOT_BOARD_IO
// leds(colours, app=False): 15 ints 0..255 (R,G,B of LEDs 1..5). False when the other
// owner holds the LEDs or the bus task is not ready yet.
static mp_obj_t core_leds(size_t n_args, const mp_obj_t *args) {
    size_t length;
    mp_obj_t *items;
    mp_obj_get_array(args[0], &length, &items);
    if (length != BOARD_IO_LEDS * 3) {
        mp_raise_ValueError(MP_ERROR_TEXT("need 15 values"));
    }
    uint8_t rgb[BOARD_IO_LEDS * 3];
    for (size_t i = 0; i < length; ++i) {
        mp_int_t value = mp_obj_get_int(items[i]);
        if (value < 0 || value > 255) {
            mp_raise_ValueError(MP_ERROR_TEXT("value 0..255"));
        }
        rgb[i] = (uint8_t)value;
    }
    bool shown = board_io_leds(rgb, n_args > 1 && mp_obj_is_true(args[1]));
    if (shown) {
        openmbot_presentation_leds(rgb);
    }
    return mp_obj_new_bool(shown);
}
static MP_DEFINE_CONST_FUN_OBJ_VAR_BETWEEN(core_leds_obj, 1, 2, core_leds);

static mp_obj_t core_leds_off(size_t n_args, const mp_obj_t *args) {
    bool shown = board_io_leds_off(n_args > 0 && mp_obj_is_true(args[0]));
    if (shown) {
        static const uint8_t dark[BOARD_IO_LEDS * 3];
        openmbot_presentation_leds(dark);
    }
    return mp_obj_new_bool(shown);
}
static MP_DEFINE_CONST_FUN_OBJ_VAR_BETWEEN(core_leds_off_obj, 0, 1, core_leds_off);

// leds_owner() -> 'app' | 'status'; leds_owner('app'|'status') sets it.
static mp_obj_t core_leds_owner(size_t n_args, const mp_obj_t *args) {
    if (n_args > 0) {
        const char *who = mp_obj_str_get_str(args[0]);
        if (strcmp(who, "app") == 0) {
            board_io_set_owner_app(true);
        } else if (strcmp(who, "status") == 0) {
            board_io_set_owner_app(false);
        } else {
            mp_raise_ValueError(MP_ERROR_TEXT("app or status"));
        }
    }
    return mp_obj_new_str(board_io_owner_app() ? "app" : "status", board_io_owner_app() ? 3 : 6);
}
static MP_DEFINE_CONST_FUN_OBJ_VAR_BETWEEN(core_leds_owner_obj, 0, 1, core_leds_owner);

// leds_brightness() -> 0..100; leds_brightness(n) sets it and re-applies the colours.
static mp_obj_t core_leds_brightness(size_t n_args, const mp_obj_t *args) {
    if (n_args > 0) {
        mp_int_t percent = mp_obj_get_int(args[0]);
        if (percent < 0 || percent > 100) {
            mp_raise_ValueError(MP_ERROR_TEXT("0..100"));
        }
        board_io_set_brightness((uint8_t)percent);
    }
    return MP_OBJ_NEW_SMALL_INT(board_io_brightness());
}
static MP_DEFINE_CONST_FUN_OBJ_VAR_BETWEEN(core_leds_brightness_obj, 0, 1, core_leds_brightness);

// lcd_pins(set_mask, clear_mask) -> bool; with (0, 0) it reports whether the bus is ready.
static mp_obj_t core_lcd_pins(mp_obj_t set_mask, mp_obj_t clear_mask) {
    return mp_obj_new_bool(board_io_lcd_pins(mp_obj_get_int(set_mask) & 0xFF, mp_obj_get_int(clear_mask) & 0xFF));
}
static MP_DEFINE_CONST_FUN_OBJ_2(core_lcd_pins_obj, core_lcd_pins);
#endif

// Read-only snapshot for the display: motion authority and Link sessions.
static mp_obj_t core_status(void) {
    mp_obj_t dict = mp_obj_new_dict(0);
    #define STORE(key, value) mp_obj_dict_store(dict, MP_OBJ_NEW_QSTR(key), (value))
    #if OPENMBOT_SIM_MOTION || OPENMBOT_MOTION
    openmbot_motion_status_t motion = openmbot_motion_status();
    STORE(MP_QSTR_motion_owner, MP_OBJ_NEW_SMALL_INT(motion.owner));
    STORE(MP_QSTR_driving, mp_obj_new_bool(motion.driving));
    STORE(MP_QSTR_maintenance, mp_obj_new_bool(motion.maintenance || openmbot_link_maintenance));
    STORE(MP_QSTR_stop_reason, MP_OBJ_NEW_SMALL_INT(motion.stop));
    #endif
    STORE(MP_QSTR_maintenance_idle_s, MP_OBJ_NEW_SMALL_INT(openmbot_link_maintenance_remaining_s()));
    uint32_t usb_age = openmbot_link_usb_frame_age_ms();
    STORE(MP_QSTR_usb_frame_age_ms, usb_age == UINT32_MAX ? mp_const_none : mp_obj_new_int_from_uint(usb_age));
    #if OPENMBOT_LINK_TCP
    STORE(MP_QSTR_tcp_open, mp_obj_new_bool(openmbot_link_tcp_session_open()));
    STORE(MP_QSTR_tcp_armed, mp_obj_new_bool(openmbot_link_tcp_session_armed()));
    #endif
    #undef STORE
    return dict;
}
static MP_DEFINE_CONST_FUN_OBJ_0(core_status_obj, core_status);

// maint_baud(rate): raise or lower UART0 during a firmware update. Allowed only
// while Link maintenance is active and rate is one of the standard bauds.
static mp_obj_t core_maint_baud(mp_obj_t rate_obj) {
    mp_int_t rate = mp_obj_get_int(rate_obj);
    if (!openmbot_link_maintenance
            || (rate != 115200 && rate != 230400 && rate != 460800 && rate != 921600)) {
        mp_raise_ValueError(MP_ERROR_TEXT("maintenance baud 115200/230400/460800/921600"));
    }
    uart_wait_tx_done(UART_NUM_0, pdMS_TO_TICKS(1000));
    uart_set_baudrate(UART_NUM_0, rate);
    return mp_const_none;
}
static MP_DEFINE_CONST_FUN_OBJ_1(core_maint_baud_obj, core_maint_baud);

// Debug mode (docs/DEBUG.md). Entering it, and closing ENCODERS or MOTOR_FRAMES, first disarms
// motion so a running setpoint ends with a stop frame; the IMU gate follows imu_hold.
static void debug_stop_motion(void) {
    #if OPENMBOT_SIM_MOTION || OPENMBOT_MOTION
    openmbot_motion_disarm(MOTION_REQUESTED_STOP);
    #endif
}

static void debug_apply_imu(void) {
    #if OPENMBOT_IMU
    static bool held;
    bool want_hold = !debug_gate_open(DEBUG_GATE_IMU);
    if (want_hold != held) {
        MP_THREAD_GIL_EXIT();
        openmbot_imu_hold(want_hold);
        MP_THREAD_GIL_ENTER();
        held = want_hold;
    }
    #endif
}

// debug_mode([on]) -> bool: query, enter (all gates closed) or leave (all gates open) debug mode.
static mp_obj_t core_debug_mode(size_t n_args, const mp_obj_t *args) {
    if (n_args > 0 && args[0] != mp_const_none) {
        bool on = mp_obj_is_true(args[0]);
        if (on != debug_mode_active()) {
            if (on) {
                debug_stop_motion();
            }
            debug_mode_set(on);
            debug_apply_imu();
        }
    }
    return mp_obj_new_bool(debug_mode_active());
}
static MP_DEFINE_CONST_FUN_OBJ_VAR_BETWEEN(core_debug_mode_obj, 0, 1, core_debug_mode);

// debug_gate(name[, on]) -> bool: is the gate open; with `on`, open or close it (debug mode only).
static mp_obj_t core_debug_gate(size_t n_args, const mp_obj_t *args) {
    size_t length;
    const char *name = mp_obj_str_get_data(args[0], &length);
    uint32_t bit = debug_gate_find(name, length);
    if (bit == 0) {
        mp_raise_ValueError(MP_ERROR_TEXT("unknown debug gate"));
    }
    if (n_args > 1 && args[1] != mp_const_none) {
        bool on = mp_obj_is_true(args[1]);
        if (!debug_mode_active()) {
            mp_raise_ValueError(MP_ERROR_TEXT("debug mode off"));
        }
        if (!on && (bit & DEBUG_GATE_ARM_REQUIRED)) {
            debug_stop_motion();
        }
        debug_gate_set(bit, on);
        if (bit == DEBUG_GATE_IMU) {
            debug_apply_imu();
        }
    }
    return mp_obj_new_bool(debug_gate_open(bit));
}
static MP_DEFINE_CONST_FUN_OBJ_VAR_BETWEEN(core_debug_gate_obj, 1, 2, core_debug_gate);

// debug_gates() -> {name: open}
static mp_obj_t core_debug_gates(void) {
    mp_obj_t dict = mp_obj_new_dict(0);
    uint32_t mask = debug_gates_mask();
    for (size_t i = 0; i < debug_gate_count(); ++i) {
        const char *name = debug_gate_name(i);
        mp_obj_dict_store(dict, mp_obj_new_str(name, strlen(name)), mp_obj_new_bool((mask & debug_gate_bit(i)) != 0));
    }
    return dict;
}
static MP_DEFINE_CONST_FUN_OBJ_0(core_debug_gates_obj, core_debug_gates);

static const mp_rom_map_elem_t core_globals[] = {
    { MP_ROM_QSTR(MP_QSTR___name__), MP_ROM_QSTR(MP_QSTR_native_core) },
    { MP_ROM_QSTR(MP_QSTR_debug_mode), MP_ROM_PTR(&core_debug_mode_obj) },
    { MP_ROM_QSTR(MP_QSTR_debug_gate), MP_ROM_PTR(&core_debug_gate_obj) },
    { MP_ROM_QSTR(MP_QSTR_debug_gates), MP_ROM_PTR(&core_debug_gates_obj) },
    { MP_ROM_QSTR(MP_QSTR_battery), MP_ROM_PTR(&core_battery_obj) },
    { MP_ROM_QSTR(MP_QSTR_encoders), MP_ROM_PTR(&core_encoders_obj) },
    { MP_ROM_QSTR(MP_QSTR_sonar), MP_ROM_PTR(&core_sonar_obj) },
    { MP_ROM_QSTR(MP_QSTR_sonar_eyes), MP_ROM_PTR(&core_sonar_eyes_obj) },
    { MP_ROM_QSTR(MP_QSTR_mbuild_raw), MP_ROM_PTR(&core_mbuild_raw_obj) },
    #if OPENMBOT_IMU
    { MP_ROM_QSTR(MP_QSTR_imu_hold), MP_ROM_PTR(&core_imu_hold_obj) },
    { MP_ROM_QSTR(MP_QSTR_imu_read_mode), MP_ROM_PTR(&core_imu_read_mode_obj) },
    { MP_ROM_QSTR(MP_QSTR_imu_rate), MP_ROM_PTR(&core_imu_rate_obj) },
    { MP_ROM_QSTR(MP_QSTR_imu_samples), MP_ROM_PTR(&core_imu_samples_obj) },
    { MP_ROM_QSTR(MP_QSTR_imu_reg), MP_ROM_PTR(&core_imu_reg_obj) },
    { MP_ROM_QSTR(MP_QSTR_imu_reg_write), MP_ROM_PTR(&core_imu_reg_write_obj) },
    { MP_ROM_QSTR(MP_QSTR_motion_event), MP_ROM_PTR(&core_motion_event_obj) },
    { MP_ROM_QSTR(MP_QSTR_wom_threshold), MP_ROM_PTR(&core_wom_threshold_obj) },
    { MP_ROM_QSTR(MP_QSTR_stuck_policy), MP_ROM_PTR(&core_stuck_policy_obj) },
    #endif
    { MP_ROM_QSTR(MP_QSTR_mbuild_probe), MP_ROM_PTR(&core_mbuild_probe_obj) },
    { MP_ROM_QSTR(MP_QSTR_mbuild_enumerate), MP_ROM_PTR(&core_mbuild_enumerate_obj) },
    { MP_ROM_QSTR(MP_QSTR_modules), MP_ROM_PTR(&core_modules_obj) },
    { MP_ROM_QSTR(MP_QSTR_color_light), MP_ROM_PTR(&core_color_light_obj) },
    { MP_ROM_QSTR(MP_QSTR_present_screen), MP_ROM_PTR(&core_present_screen_obj) },
    { MP_ROM_QSTR(MP_QSTR_color_light_raw), MP_ROM_PTR(&core_color_light_raw_obj) },
    { MP_ROM_QSTR(MP_QSTR_color_sensor), MP_ROM_PTR(&core_color_sensor_obj) },
    { MP_ROM_QSTR(MP_QSTR_color_light_brightness), MP_ROM_PTR(&core_color_light_brightness_obj) },
    { MP_ROM_QSTR(MP_QSTR_report_mode), MP_ROM_PTR(&core_report_mode_obj) },
    #if OPENMBOT_EDGE
    { MP_ROM_QSTR(MP_QSTR_edge_policy), MP_ROM_PTR(&core_edge_policy_obj) },
    { MP_ROM_QSTR(MP_QSTR_edge_override), MP_ROM_PTR(&core_edge_override_obj) },
    #endif
    { MP_ROM_QSTR(MP_QSTR_drivers), MP_ROM_PTR(&core_drivers_obj) },
    { MP_ROM_QSTR(MP_QSTR_health), MP_ROM_PTR(&core_health_obj) },
    { MP_ROM_QSTR(MP_QSTR_status), MP_ROM_PTR(&core_status_obj) },
    { MP_ROM_QSTR(MP_QSTR_maint_baud), MP_ROM_PTR(&core_maint_baud_obj) },
    #if OPENMBOT_ESTIMATION
    { MP_ROM_QSTR(MP_QSTR_odometry), MP_ROM_PTR(&openmbot_estimation_odometry_obj) },
    { MP_ROM_QSTR(MP_QSTR_odometry_history), MP_ROM_PTR(&openmbot_estimation_history_obj) },
    #endif
    #if OPENMBOT_IMPACT_H0
    { MP_ROM_QSTR(MP_QSTR_virtual_bumper), MP_ROM_PTR(&openmbot_virtual_bumper_obj) },
    #endif
    #if OPENMBOT_HISTORY
    { MP_ROM_QSTR(MP_QSTR_history_blocks), MP_ROM_PTR(&openmbot_history_blocks_obj) },
    { MP_ROM_QSTR(MP_QSTR_history_status), MP_ROM_PTR(&openmbot_history_status_obj) },
    #endif
    #if OPENMBOT_BOARD_IO
    { MP_ROM_QSTR(MP_QSTR_leds), MP_ROM_PTR(&core_leds_obj) },
    { MP_ROM_QSTR(MP_QSTR_leds_off), MP_ROM_PTR(&core_leds_off_obj) },
    { MP_ROM_QSTR(MP_QSTR_leds_owner), MP_ROM_PTR(&core_leds_owner_obj) },
    { MP_ROM_QSTR(MP_QSTR_leds_brightness), MP_ROM_PTR(&core_leds_brightness_obj) },
    { MP_ROM_QSTR(MP_QSTR_lcd_pins), MP_ROM_PTR(&core_lcd_pins_obj) },
    { MP_ROM_QSTR(MP_QSTR_expander_inputs), MP_ROM_PTR(&core_expander_inputs_obj) },
    { MP_ROM_QSTR(MP_QSTR_buttons), MP_ROM_PTR(&core_buttons_obj) },
    { MP_ROM_QSTR(MP_QSTR_panel_menu_active), MP_ROM_PTR(&core_panel_menu_active_obj) },
    #endif
    #if OPENMBOT_GAMEPAD
    { MP_ROM_QSTR(MP_QSTR_gamepad), MP_ROM_PTR(&core_gamepad_obj) },
    { MP_ROM_QSTR(MP_QSTR_gamepad_pair), MP_ROM_PTR(&core_gamepad_pair_obj) },
    { MP_ROM_QSTR(MP_QSTR_gamepad_pairing), MP_ROM_PTR(&core_gamepad_pairing_obj) },
    { MP_ROM_QSTR(MP_QSTR_gamepad_mode), MP_ROM_PTR(&core_gamepad_mode_obj) },
    { MP_ROM_QSTR(MP_QSTR_gamepad_auto_wake), MP_ROM_PTR(&core_gamepad_auto_wake_obj) },
    #endif
    #if OPENMBOT_LINK_TCP
    { MP_ROM_QSTR(MP_QSTR_link_tcp_start), MP_ROM_PTR(&core_link_tcp_start_obj) },
    { MP_ROM_QSTR(MP_QSTR_ota_state), MP_ROM_PTR(&core_ota_state_obj) },
    #endif
    #if OPENMBOT_AUDIO
    { MP_ROM_QSTR(MP_QSTR_audio_pins), MP_ROM_PTR(&openmbot_audio_pins_obj) },
    { MP_ROM_QSTR(MP_QSTR_audio_tone), MP_ROM_PTR(&openmbot_audio_tone_obj) },
    { MP_ROM_QSTR(MP_QSTR_audio_play), MP_ROM_PTR(&openmbot_audio_play_obj) },
    { MP_ROM_QSTR(MP_QSTR_audio_stop), MP_ROM_PTR(&openmbot_audio_stop_obj) },
    { MP_ROM_QSTR(MP_QSTR_audio_volume), MP_ROM_PTR(&openmbot_audio_volume_obj) },
    { MP_ROM_QSTR(MP_QSTR_audio_status), MP_ROM_PTR(&openmbot_audio_status_obj) },
    { MP_ROM_QSTR(MP_QSTR_audio_probe_tone), MP_ROM_PTR(&openmbot_audio_probe_tone_obj) },
    { MP_ROM_QSTR(MP_QSTR_mic_level), MP_ROM_PTR(&openmbot_mic_level_obj) },
    { MP_ROM_QSTR(MP_QSTR_mic_features), MP_ROM_PTR(&openmbot_mic_features_obj) },
    { MP_ROM_QSTR(MP_QSTR_mic_read), MP_ROM_PTR(&openmbot_mic_read_obj) },
    { MP_ROM_QSTR(MP_QSTR_mic_probe), MP_ROM_PTR(&openmbot_mic_probe_obj) },
    #endif
    #if OPENMBOT_MAVLINK
    { MP_ROM_QSTR(MP_QSTR_mavlink_start), MP_ROM_PTR(&core_mavlink_start_obj) },
    #endif
    #if OPENMBOT_POWER
    { MP_ROM_QSTR(MP_QSTR_power_config), MP_ROM_PTR(&core_power_config_obj) },
    { MP_ROM_QSTR(MP_QSTR_power_level), MP_ROM_PTR(&core_power_level_obj) },
    { MP_ROM_QSTR(MP_QSTR_power_keep_awake), MP_ROM_PTR(&core_power_keep_awake_obj) },
    { MP_ROM_QSTR(MP_QSTR_power_checkin_pending), MP_ROM_PTR(&core_power_checkin_pending_obj) },
    #endif
    { MP_ROM_QSTR(MP_QSTR_mem), MP_ROM_PTR(&core_mem_obj) },
    { MP_ROM_QSTR(MP_QSTR_errors), MP_ROM_PTR(&core_errors_obj) },
    { MP_ROM_QSTR(MP_QSTR_event), MP_ROM_PTR(&core_event_obj) },
    #if OPENMBOT_HW
    { MP_ROM_QSTR(MP_QSTR_system_reset), MP_ROM_PTR(&core_system_reset_obj) },
    { MP_ROM_QSTR(MP_QSTR_last_reset), MP_ROM_PTR(&core_last_reset_obj) },
    { MP_ROM_QSTR(MP_QSTR_shield_state), MP_ROM_PTR(&core_shield_state_obj) },
    { MP_ROM_QSTR(MP_QSTR_power_state), MP_ROM_PTR(&core_power_state_obj) },
    { MP_ROM_QSTR(MP_QSTR_chassis_sense), MP_ROM_PTR(&core_chassis_sense_obj) },
    { MP_ROM_QSTR(MP_QSTR_peripheral), MP_ROM_PTR(&core_peripheral_obj) },
    { MP_ROM_QSTR(MP_QSTR_peripherals), MP_ROM_PTR(&core_peripherals_obj) },
    { MP_ROM_QSTR(MP_QSTR_peripheral_report), MP_ROM_PTR(&core_peripheral_report_obj) },
    { MP_ROM_QSTR(MP_QSTR_lcd_panel_request), MP_ROM_PTR(&core_lcd_panel_request_obj) },
    { MP_ROM_QSTR(MP_QSTR_hw_step), MP_ROM_PTR(&core_hw_step_obj) },
    { MP_ROM_QSTR(MP_QSTR_boot_options), MP_ROM_PTR(&core_boot_options_obj) },
    { MP_ROM_QSTR(MP_QSTR_mbuild_recover), MP_ROM_PTR(&core_mbuild_recover_obj) },
    #if OPENMBOT_BOARD_IO
    { MP_ROM_QSTR(MP_QSTR_aw_probe), MP_ROM_PTR(&core_aw_probe_obj) },
    #endif
    #endif
};
static MP_DEFINE_CONST_DICT(core_dict, core_globals);
const mp_obj_module_t native_core_module = {
    .base = { &mp_type_module },
    .globals = (mp_obj_dict_t *)&core_dict,
};
MP_REGISTER_MODULE(MP_QSTR_native_core, native_core_module);
