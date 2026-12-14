/* SPDX-License-Identifier: MIT */
// DualShock 4 over Bluetooth Classic through Bluepad32 on BTstack (docs/GAMEPAD.md). BTstack
// runs in its own task; every callback below runs on it. The report callback and the lease path
// allocate nothing, never log and only take the short spinlock to publish the latest state.

#include <string.h>

#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/idf_additions.h"
#include "freertos/task.h"
#include "nvs_flash.h"

#include <btstack_port_esp32.h>
#include <btstack_run_loop.h>
#include <esp_coexist.h>
#include <gap.h>
#include <uni.h>

#include "drivers.h"
#include "gamepad.h"
#include "gamepad_logic.h"
#include "motion.h"

#define BT_TASK_STACK 8192
#define BT_TASK_PRIORITY 4
#define BT_TASK_CORE 0
#define WATCHDOG_MS 50
// Radio duty (docs/GAMEPAD.md "Cost and coexistence"): scanning only inside a pairing window,
// otherwise at most a ~1 % page scan so a bonded controller can reconnect with its PS button.
#define PAIRING_WINDOW_MS 60000
#define PAGE_SCAN_INTERVAL 0x0800  // 1.28 s in 0.625 ms slots
#define PAGE_SCAN_WINDOW 0x0012    // 11.25 ms

static portMUX_TYPE state_lock = portMUX_INITIALIZER_UNLOCKED;
static openmbot_gamepad_t latest;   // guarded by state_lock
static int64_t latest_us;           // guarded by state_lock
static uint32_t drops;              // guarded by state_lock
static bool started;
static volatile bool pair_request;
static uint8_t scan_state = GAMEPAD_SCAN_OFF;  // guarded by state_lock
static int64_t pairing_deadline_us;            // guarded by state_lock
static uint32_t radio_changes;                 // guarded by state_lock

// BTstack thread only.
static gp_machine_t machine;
static uni_hid_device_t *active;
static int64_t previous_report_us;
static bool pairing;
static btstack_timer_source_t watchdog;
static btstack_context_callback_registration_t pair_registration;

static uint32_t now_ms(void) {
    return (uint32_t)(esp_timer_get_time() / 1000);
}

static void publish_mode(void) {
    portENTER_CRITICAL(&state_lock);
    latest.mode = machine.mode;
    latest.connected = machine.mode != GP_DISCONNECTED;
    portEXIT_CRITICAL(&state_lock);
}

// Lightbar: green armed, amber connected. Runs on mode changes only, not per report.
static void update_lightbar(void) {
    if (active == NULL || active->report_parser.set_lightbar_color == NULL) {
        return;
    }
    if (machine.mode == GP_ARMED) {
        active->report_parser.set_lightbar_color(active, 0, 255, 0);
    } else {
        active->report_parser.set_lightbar_color(active, 255, 120, 0);
    }
}

// Lease path: map one machine output onto the motion authority.
static void apply_output(const gp_output_t *out) {
    switch (out->action) {
    case GP_ACT_ARMED:
        // Never take ownership while another owner is armed.
        if (!openmbot_motion_arm(MOTION_GAMEPAD)) {
            gp_disarm(&machine);
        }
        break;
    case GP_ACT_DRIVE: {
        openmbot_motion_status_t status = openmbot_motion_status();
        if (status.owner != MOTION_GAMEPAD && !openmbot_motion_arm(MOTION_GAMEPAD)) {
            gp_disarm(&machine);
            break;
        }
        if (!openmbot_motion_drive(MOTION_GAMEPAD, out->linear_mm_s, out->angular_mrad_s, GP_LEASE_MS)) {
            // The authority refused (stale encoders, lease lost): stand down rather than retry blind.
            openmbot_motion_disarm_owner(MOTION_GAMEPAD, MOTION_LINK_LOST);
            gp_disarm(&machine);
        }
        break;
    }
    case GP_ACT_STOP:
        openmbot_motion_disarm_owner(MOTION_GAMEPAD, MOTION_REQUESTED_STOP);
        break;
    case GP_ACT_DISARM:
        openmbot_motion_disarm_owner(MOTION_GAMEPAD, MOTION_REQUESTED_STOP);
        break;
    default:
        break;
    }
}

static void on_controller_data(uni_hid_device_t *d, uni_controller_t *ctl) {
    if (d != active || ctl->klass != UNI_CONTROLLER_CLASS_GAMEPAD) {
        return;
    }
    const uni_gamepad_t *gp = &ctl->gamepad;
    int64_t now_us = esp_timer_get_time();
    uint32_t t_ms = (uint32_t)(now_us / 1000);
    bool gap = previous_report_us != 0 && now_us - previous_report_us > GP_STALE_MS * 1000;
    previous_report_us = now_us;

    gp_mode_t before = machine.mode;
    gp_input_t in = {
        .now_ms = t_ms,
        .ly = gp->axis_y, .rx = gp->axis_rx, .r2 = gp->throttle,
        .l1 = (gp->buttons & BUTTON_SHOULDER_L) != 0,
        .r1 = (gp->buttons & BUTTON_SHOULDER_R) != 0,
        .circle = (gp->buttons & BUTTON_B) != 0,
        .ps = (gp->misc_buttons & MISC_BUTTON_SYSTEM) != 0,
    };
    gp_output_t out = gp_step(&machine, &in);
    apply_output(&out);

    portENTER_CRITICAL(&state_lock);
    latest.mode = machine.mode;
    latest.connected = true;
    latest.dpad = gp->dpad;
    latest.misc = gp->misc_buttons;
    latest.buttons = gp->buttons;
    latest.lx = gp->axis_x;
    latest.ly = gp->axis_y;
    latest.rx = gp->axis_rx;
    latest.ry = gp->axis_ry;
    latest.l2 = gp->brake;
    latest.r2 = gp->throttle;
    latest_us = now_us;
    if (gap) {
        ++drops;
    }
    portEXIT_CRITICAL(&state_lock);
    drivers_note_ok(DRV_GAMEPAD, now_us);

    if (machine.mode != before) {
        update_lightbar();
    }
}

static void close_pairing(void);

static void watchdog_fire(btstack_timer_source_t *timer) {
    if (pairing && esp_timer_get_time() >= pairing_deadline_us) {
        close_pairing();
    }
    if (gp_timeout(&machine, now_ms())) {
        openmbot_motion_disarm_owner(MOTION_GAMEPAD, MOTION_LINK_LOST);
        publish_mode();
        update_lightbar();
    }
    btstack_run_loop_set_timer(timer, WATCHDOG_MS);
    btstack_run_loop_add_timer(timer);
}

// Single place that decides what the radio does (BTstack thread). Connected: no scanning at all and
// a balanced coexistence preference. Pairing window: inquiry (and BLE scan if enabled) plus page scan.
// Bonded but absent: page scan only, ~1 % duty, Wi-Fi preferred. Nothing bonded: not even page scan.
static void apply_radio(void) {
    uint8_t state;
    esp_coex_prefer_t prefer = ESP_COEX_PREFER_WIFI;
    const bd_addr_t *addresses;
    int bonded = 0;
    uni_bt_allowlist_get_all(&addresses, &bonded);
    if (active != NULL) {
        state = GAMEPAD_SCAN_OFF;
        prefer = ESP_COEX_PREFER_BALANCE;
        uni_bt_stop_scanning_unsafe();
        gap_connectable_control(0);
        gap_discoverable_control(0);
    } else if (pairing) {
        state = GAMEPAD_SCAN_PAIRING;
        prefer = ESP_COEX_PREFER_BALANCE;
        gap_set_page_scan_type(PAGE_SCAN_MODE_INTERLACED);
        gap_connectable_control(1);
        uni_bt_start_scanning_and_autoconnect_unsafe();
    } else if (bonded > 0) {
        state = GAMEPAD_SCAN_PAGE;
        uni_bt_stop_scanning_unsafe();
        gap_set_page_scan_type(PAGE_SCAN_MODE_STANDARD);
        gap_set_page_scan_activity(PAGE_SCAN_INTERVAL, PAGE_SCAN_WINDOW);
        gap_connectable_control(1);
    } else {
        state = GAMEPAD_SCAN_OFF;
        uni_bt_stop_scanning_unsafe();
        gap_connectable_control(0);
    }
    esp_coex_preference_set(prefer);
    portENTER_CRITICAL(&state_lock);
    if (scan_state != state) {
        ++radio_changes;
    }
    scan_state = state;
    if (!pairing) {
        pairing_deadline_us = 0;
    }
    portEXIT_CRITICAL(&state_lock);
}

static void close_pairing(void) {
    pairing = false;
    pair_request = false;
    // Closing the window without a new controller restores the stored one.
    const bd_addr_t *addresses;
    int total = 0;
    uni_bt_allowlist_get_all(&addresses, &total);
    uni_bt_allowlist_set_enabled(total > 0);
    apply_radio();
}

static void set_pairing(void *context) {
    (void)context;
    if (pair_request && active == NULL) {
        pairing = true;
        uni_bt_allowlist_set_enabled(false);
        portENTER_CRITICAL(&state_lock);
        pairing_deadline_us = esp_timer_get_time() + (int64_t)PAIRING_WINDOW_MS * 1000;
        portEXIT_CRITICAL(&state_lock);
        apply_radio();
    } else {
        close_pairing();
    }
}

static void platform_init(int argc, const char **argv) {
    ARG_UNUSED(argc);
    ARG_UNUSED(argv);
}

static void platform_on_init_complete(void) {
    uni_bt_allow_incoming_connections(true);  // a stored controller reconnects with its PS button
    const bd_addr_t *addresses;
    int total = 0;
    uni_bt_allowlist_get_all(&addresses, &total);
    uni_bt_allowlist_set_enabled(total > 0);
    apply_radio();
    btstack_run_loop_set_timer_handler(&watchdog, watchdog_fire);
    btstack_run_loop_set_timer(&watchdog, WATCHDOG_MS);
    btstack_run_loop_add_timer(&watchdog);
}

static uni_error_t platform_on_device_discovered(bd_addr_t addr, const char *name, uint16_t cod, uint8_t rssi) {
    ARG_UNUSED(addr);
    ARG_UNUSED(name);
    ARG_UNUSED(cod);
    ARG_UNUSED(rssi);
    return pairing && active == NULL ? UNI_ERROR_SUCCESS : UNI_ERROR_IGNORE_DEVICE;
}

static void platform_on_device_connected(uni_hid_device_t *d) {
    ARG_UNUSED(d);
}

static uni_error_t platform_on_device_ready(uni_hid_device_t *d) {
    if (active != NULL) {
        return UNI_ERROR_IGNORE_DEVICE;  // one controller only
    }
    if (pairing) {
        // The controller that completes pairing replaces the stored one.
        uni_bt_allowlist_remove_all();
        uni_bt_allowlist_add_addr(d->conn.btaddr);
        uni_bt_allowlist_set_enabled(true);
        pairing = false;
        pair_request = false;
    } else if (!uni_bt_allowlist_is_enabled() || !uni_bt_allowlist_is_allowed_addr(d->conn.btaddr)) {
        return UNI_ERROR_IGNORE_DEVICE;  // never paired through gamepad_pair(True)
    }
    active = d;
    drivers_set_present(DRV_GAMEPAD, true, 0, 0);
    previous_report_us = 0;
    gp_connect(&machine, now_ms());
    publish_mode();
    update_lightbar();
    apply_radio();  // connected: scanning off, balanced coexistence
    return UNI_ERROR_SUCCESS;
}

static void platform_on_device_disconnected(uni_hid_device_t *d) {
    if (d != active) {
        return;
    }
    openmbot_motion_disarm_owner(MOTION_GAMEPAD, MOTION_LINK_LOST);
    gp_disconnect(&machine);
    active = NULL;
    drivers_set_present(DRV_GAMEPAD, false, 0, 0);
    publish_mode();
    apply_radio();  // back to page scan (or off when nothing is bonded)
}

static void platform_on_oob_event(uni_platform_oob_event_t event, void *data) {
    ARG_UNUSED(event);
    ARG_UNUSED(data);
}

static const uni_property_t *platform_get_property(uni_property_idx_t idx) {
    ARG_UNUSED(idx);
    return NULL;
}

static struct uni_platform *platform(void) {
    static struct uni_platform plat = {
        .name = "openmbot",
        .init = platform_init,
        .on_init_complete = platform_on_init_complete,
        .on_device_discovered = platform_on_device_discovered,
        .on_device_connected = platform_on_device_connected,
        .on_device_disconnected = platform_on_device_disconnected,
        .on_device_ready = platform_on_device_ready,
        .on_oob_event = platform_on_oob_event,
        .on_controller_data = on_controller_data,
        .get_property = platform_get_property,
    };
    return &plat;
}

static void bt_task(void *arg) {
    (void)arg;
    esp_err_t nvs = nvs_flash_init();  // BTstack keeps its link keys here; MicroPython opens it later
    if (nvs == ESP_ERR_NVS_NO_FREE_PAGES || nvs == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        nvs_flash_erase();
        nvs_flash_init();
    }
    btstack_init();
    uni_platform_set_custom(platform());
    uni_init(0, NULL);
    btstack_run_loop_execute();  // does not return
    vTaskDelete(NULL);
}

void openmbot_gamepad_start(void) {
    if (started) {
        return;
    }
    started = true;
    drivers_set_present(DRV_GAMEPAD, false, 0, 0);
    pair_registration.callback = set_pairing;
    xTaskCreatePinnedToCore(bt_task, "core_gamepad", BT_TASK_STACK, NULL, BT_TASK_PRIORITY, NULL, BT_TASK_CORE);
}

void openmbot_gamepad_pair(bool on) {
    if (!started) {
        return;
    }
    pair_request = on;
    btstack_run_loop_execute_on_main_thread(&pair_registration);
}

bool openmbot_gamepad_read(openmbot_gamepad_t *out) {
    portENTER_CRITICAL(&state_lock);
    *out = latest;
    int64_t at = latest_us;
    portEXIT_CRITICAL(&state_lock);
    out->age_ms = at ? (uint32_t)((esp_timer_get_time() - at) / 1000) : 0;
    return at != 0 && out->connected;
}

uint32_t openmbot_gamepad_pairing_left_s(void) {
    return openmbot_gamepad_health().pairing_left_s;
}

openmbot_gamepad_health_t openmbot_gamepad_health(void) {
    driver_health_t row = drivers_get(DRV_GAMEPAD);
    openmbot_gamepad_health_t health;
    portENTER_CRITICAL(&state_lock);
    health.connected = latest.connected;
    health.drops = drops;
    health.scan_state = scan_state;
    health.radio_changes = radio_changes;
    int64_t left_us = pairing_deadline_us - esp_timer_get_time();
    health.pairing_left_s = scan_state == GAMEPAD_SCAN_PAIRING && left_us > 0 ? (uint32_t)((left_us + 999999) / 1000000) : 0;
    portEXIT_CRITICAL(&state_lock);
    bool recent = row.last_us != 0 && esp_timer_get_time() - row.last_us < 2000000;
    health.rate_hz = recent ? row.rate_mhz * 0.001f : 0.0f;
    return health;
}
