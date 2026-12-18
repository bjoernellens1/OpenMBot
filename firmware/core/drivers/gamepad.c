/* SPDX-License-Identifier: MIT */
// DualShock 4 over Bluetooth Classic through Bluepad32 on BTstack (docs/GAMEPAD.md). BTstack
// runs in its own task; every callback below runs on it. The report callback and the lease path
// allocate nothing, never log and only take the short spinlock to publish the latest state.

#include <string.h>

#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/idf_additions.h"
#include "freertos/task.h"
#include "esp_bt.h"
#include "nvs.h"
#include "nvs_flash.h"

#include <btstack_port_esp32.h>
#include <btstack_run_loop.h>
#include <esp_coexist.h>
#include <gap.h>
#include <bt/uni_bt_service.h>
#include <bt/uni_bt_setup.h>
#include <uni.h>
#include <uni_utils.h>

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
// Gamepad mode (docs/GAMEPAD.md): Bluetooth is powered off unless the mode is on, so Wi-Fi owns the
// radio by default. The mode persists in NVS and falls back to off when no controller shows up.
#define GAMEPAD_IDLE_OFF_MS 600000  // 10 min with the mode on and no controller connected
#define NVS_NAMESPACE "openmbot"
#define NVS_KEY_MODE "gpmode"

static portMUX_TYPE state_lock = portMUX_INITIALIZER_UNLOCKED;
static openmbot_gamepad_t latest;   // guarded by state_lock
static int64_t latest_us;           // guarded by state_lock
static uint32_t drops;              // guarded by state_lock
static bool started;
// Bluetooth memory release: with gamepad mode off at boot the controller is never started and its ~60 KB of
// static DRAM (BTDM data/bss) is returned to the heap (internal RAM audit, docs/MEMORY.md). Gamepad mode set while
// released is persisted and takes effect after the next reboot.
static bool bt_released;
static bool reboot_needed;
static volatile bool pair_request;
static uint8_t scan_state = GAMEPAD_SCAN_OFF;  // guarded by state_lock
static int64_t pairing_deadline_us;            // guarded by state_lock
static uint32_t radio_changes;                 // guarded by state_lock
static volatile bool mode_on;                  // gamepad mode, default off, persisted in NVS
static volatile bool powered;                  // HCI working; written under state_lock
static volatile bool sniff_active;             // ACL link in sniff mode; written on the BTstack thread
static volatile bool coex_wifi;                // last coexistence preference was Wi-Fi

// BTstack thread only.
static gp_machine_t machine;
static uni_hid_device_t *active;
static int64_t previous_report_us;
static bool pairing;
static btstack_timer_source_t watchdog;
static btstack_context_callback_registration_t pair_registration;
static btstack_context_callback_registration_t mode_registration;
static btstack_packet_callback_registration_t hci_registration;
static uint8_t sniff_requests;       // sniff attempts on the current connection
static bool hci_on = true;           // uni_init() powers the HCI on
static int64_t idle_since_us;        // mode on and no controller since then
static volatile bool mode_request;

static uint32_t now_ms(void) {
    return (uint32_t)(esp_timer_get_time() / 1000);
}

static void publish_mode(void) {
    portENTER_CRITICAL(&state_lock);
    latest.mode = machine.mode;
    latest.speed_percent = machine.speed_percent;
    latest.lightbar_rgb = gp_lightbar_rgb(machine.mode);
    latest.connected = machine.mode != GP_DISCONNECTED;
    portEXIT_CRITICAL(&state_lock);
}

// DS4 input report interval (docs/GAMEPAD.md). Bluepad32 resets the interval to 4 ms (250 Hz) in every
// output report it sends, so this runs after each of them; flags 0 leaves lightbar and rumble alone.
static void ds4_set_poll_rate(void) {
    if (GP_DS4_POLL_MS == 0 || active == NULL || active->controller_type != CONTROLLER_TYPE_PS4Controller) {
        return;
    }
    uint8_t report[79] = {0};  // transaction header, report id 0x11, 73 data bytes, CRC32
    report[0] = 0xA2;          // DATA | OUTPUT
    report[1] = 0x11;
    report[2] = gp_ds4_poll_flags(GP_DS4_POLL_MS);
    uint32_t crc = ~uni_crc32_le(0xffffffff, report, sizeof(report) - 4);
    memcpy(&report[sizeof(report) - 4], &crc, sizeof(crc));
    uni_hid_device_send_intr_report(active, report, sizeof(report));
}

// Sniff mode: the radio wakes only at the sniff anchor instead of every slot. A controller that
// refuses stays in active mode (sniff_active false), and the coexistence preference follows.
static void request_sniff(void) {
    if (!GP_SNIFF_ENABLE || active == NULL || sniff_active || sniff_requests >= GP_SNIFF_MAX_REQUESTS) {
        return;
    }
    ++sniff_requests;
    gap_sniff_mode_enter(active->conn.handle, GP_SNIFF_MIN_SLOTS, GP_SNIFF_MAX_SLOTS, GP_SNIFF_ATTEMPT, GP_SNIFF_TIMEOUT);
}

// Lightbar: green armed, amber connected. Runs on mode changes only, not per report.
static void update_lightbar(void) {
    if (active == NULL || active->report_parser.set_lightbar_color == NULL) {
        return;
    }
    uint32_t color = gp_lightbar_rgb(machine.mode);
    active->report_parser.set_lightbar_color(active, color >> 16, (color >> 8) & 0xff, color & 0xff);
    ds4_set_poll_rate();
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
        .speed_up = (gp->dpad & DPAD_UP) != 0,
        .speed_down = (gp->dpad & DPAD_DOWN) != 0,
    };
    gp_output_t out = gp_step(&machine, &in);
    apply_output(&out);

    portENTER_CRITICAL(&state_lock);
    latest.mode = machine.mode;
    latest.speed_percent = machine.speed_percent;
    latest.lightbar_rgb = gp_lightbar_rgb(machine.mode);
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
static void mode_set(bool on, bool persist);
static void mode_save(void);
static void mode_power_on(void);

static void watchdog_fire(btstack_timer_source_t *timer) {
    if (pairing && esp_timer_get_time() >= pairing_deadline_us) {
        close_pairing();
    }
    if (mode_on && active == NULL && esp_timer_get_time() - idle_since_us >= (int64_t)GAMEPAD_IDLE_OFF_MS * 1000) {
        mode_set(false, true);  // forgotten gamepad mode: give the radio back to Wi-Fi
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
    if (!mode_on || !hci_on || !powered) {
        return;  // powered off: mode_power_off() owns the radio state; the HCI event re-applies on power on
    }
    uint8_t state;
    esp_coex_prefer_t prefer = ESP_COEX_PREFER_WIFI;
    const bd_addr_t *addresses;
    int bonded = 0;
    uni_bt_allowlist_get_all(&addresses, &bonded);
    if (active != NULL) {
        state = GAMEPAD_SCAN_OFF;
        // Sniffing at <= 100 Hz needs little airtime and tolerates a missed anchor (baseband retransmits,
        // lease expiry is independent), so Wi-Fi wins conflicts; without sniff keep the link stable.
        prefer = (GP_COEX_SNIFF_WIFI && sniff_active) ? ESP_COEX_PREFER_WIFI : ESP_COEX_PREFER_BALANCE;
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
    coex_wifi = prefer == ESP_COEX_PREFER_WIFI;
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
        if (!mode_on) {
            mode_on = true;  // pairing turns gamepad mode on and leaves it on
            mode_save();
            mode_power_on();
        }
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

static void mode_save(void) {
    nvs_handle_t handle;
    if (nvs_open(NVS_NAMESPACE, NVS_READWRITE, &handle) == ESP_OK) {
        nvs_set_u8(handle, NVS_KEY_MODE, mode_on ? 1 : 0);
        nvs_commit(handle);
        nvs_close(handle);
    }
}

// Gamepad mode off (BTstack thread): drop any controller, power the HCI off (the ESP VHCI transport
// then disables the controller) and give Wi-Fi the whole radio.
static void mode_power_off(void) {
    pairing = false;
    pair_request = false;
    if (active != NULL) {
        openmbot_motion_disarm_owner(MOTION_GAMEPAD, MOTION_LINK_LOST);
        gp_disconnect(&machine);
        active = NULL;
        drivers_set_present(DRV_GAMEPAD, false, 0, 0);
        publish_mode();
    }
    if (hci_on) {
        hci_power_control(HCI_POWER_OFF);
        hci_on = false;
    }
    esp_coex_preference_set(ESP_COEX_PREFER_WIFI);
    coex_wifi = true;
    sniff_active = false;
    portENTER_CRITICAL(&state_lock);
    if (scan_state != GAMEPAD_SCAN_OFF) {
        ++radio_changes;
    }
    scan_state = GAMEPAD_SCAN_OFF;
    pairing_deadline_us = 0;
    powered = false;
    portEXIT_CRITICAL(&state_lock);
}

// Gamepad mode on (BTstack thread): power the HCI on; the HCI event handler applies the radio policy
// once it is working.
static void mode_power_on(void) {
    idle_since_us = esp_timer_get_time();
    if (!hci_on) {
        hci_on = true;
        hci_power_control(HCI_POWER_ON);
    }
}

static void mode_set(bool on, bool persist) {
    if (on == mode_on) {
        return;
    }
    mode_on = on;
    if (persist) {
        mode_save();
    }
    if (on) {
        mode_power_on();
    } else {
        mode_power_off();
    }
}

static void mode_callback(void *context) {
    (void)context;
    mode_set(mode_request, true);
}

static void hci_event(uint8_t packet_type, uint16_t channel, uint8_t *packet, uint16_t size) {
    (void)channel;
    (void)size;
    if (packet_type == HCI_EVENT_PACKET && hci_event_packet_get_type(packet) == HCI_EVENT_MODE_CHANGE) {
        if (active != NULL && hci_event_mode_change_get_handle(packet) == active->conn.handle) {
            bool sniffing = hci_event_mode_change_get_status(packet) == ERROR_CODE_SUCCESS &&
                hci_event_mode_change_get_mode(packet) == 2;
            if (sniffing != sniff_active) {
                sniff_active = sniffing;
                apply_radio();
            }
            if (!sniffing) {
                request_sniff();  // peer left sniff or refused: retry a few times, then stay active
            }
        }
        return;
    }
    if (packet_type != HCI_EVENT_PACKET || hci_event_packet_get_type(packet) != BTSTACK_EVENT_STATE) {
        return;
    }
    uint8_t state = btstack_event_state_get_state(packet);
    bool working = state == HCI_STATE_WORKING;
    portENTER_CRITICAL(&state_lock);
    powered = working;
    portEXIT_CRITICAL(&state_lock);
    // A later power on: Bluepad32 only runs its setup once, so re-assert our own policy here.
    if (working && uni_bt_setup_is_ready()) {
        idle_since_us = esp_timer_get_time();
        apply_radio();
    }
}

static void platform_init(int argc, const char **argv) {
    ARG_UNUSED(argc);
    ARG_UNUSED(argv);
    // The local USB API owns pairing and configuration. Keep the BLE service off.
    uni_bt_service_set_enabled(false);
}

static void platform_on_init_complete(void) {
    uni_bt_allow_incoming_connections(true);  // a stored controller reconnects with its PS button
    const bd_addr_t *addresses;
    int total = 0;
    uni_bt_allowlist_get_all(&addresses, &total);
    uni_bt_allowlist_set_enabled(total > 0);
    idle_since_us = esp_timer_get_time();
    if (mode_on) {
        apply_radio();
    } else {
        mode_power_off();  // default: Bluetooth off, Wi-Fi gets the whole radio
    }
    btstack_run_loop_set_timer_handler(&watchdog, watchdog_fire);
    btstack_run_loop_set_timer(&watchdog, WATCHDOG_MS);
    btstack_run_loop_add_timer(&watchdog);
}

static uni_error_t platform_on_device_discovered(bd_addr_t addr, const char *name, uint16_t cod, uint8_t rssi) {
    ARG_UNUSED(addr);
    ARG_UNUSED(name);
    ARG_UNUSED(rssi);
    if ((cod & 0x1F00) != 0x0500) {
        return UNI_ERROR_IGNORE_DEVICE;  // peripherals only (Bluepad32's inquiry filter is gone after a power cycle)
    }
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
    sniff_active = false;
    sniff_requests = 0;
    drivers_set_present(DRV_GAMEPAD, true, 0, 0);
    previous_report_us = 0;
    gp_connect(&machine, now_ms());
    publish_mode();
    update_lightbar();
    apply_radio();  // connected: scanning off, balanced coexistence until sniff is confirmed
    request_sniff();
    return UNI_ERROR_SUCCESS;
}

static void platform_on_device_disconnected(uni_hid_device_t *d) {
    if (d != active) {
        return;
    }
    openmbot_motion_disarm_owner(MOTION_GAMEPAD, MOTION_LINK_LOST);
    gp_disconnect(&machine);
    active = NULL;
    sniff_active = false;
    idle_since_us = esp_timer_get_time();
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
    btstack_init();
    uni_platform_set_custom(platform());
    uni_init(0, NULL);
    hci_registration.callback = hci_event;
    hci_add_event_handler(&hci_registration);
    btstack_run_loop_execute();  // does not return
    vTaskDelete(NULL);
}

void openmbot_gamepad_start(void) {
    if (started) {
        return;
    }
    started = true;
    esp_err_t nvs = nvs_flash_init();  // BTstack keeps its link keys here; MicroPython opens it later
    if (nvs == ESP_ERR_NVS_NO_FREE_PAGES || nvs == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        nvs_flash_erase();
        nvs_flash_init();
    }
    nvs_handle_t handle;
    uint8_t stored = 0;
    if (nvs_open(NVS_NAMESPACE, NVS_READONLY, &handle) == ESP_OK) {
        nvs_get_u8(handle, NVS_KEY_MODE, &stored);
        nvs_close(handle);
    }
    mode_on = stored != 0;  // default off
    drivers_set_present(DRV_GAMEPAD, false, 0, 0);
    if (!mode_on) {
        bt_released = esp_bt_controller_mem_release(ESP_BT_MODE_BTDM) == ESP_OK;
        if (bt_released) {
            return;  // no BTstack task, no controller: gamepad mode needs a reboot to start it
        }
    }
    pair_registration.callback = set_pairing;
    mode_registration.callback = mode_callback;
    xTaskCreatePinnedToCore(bt_task, "core_gamepad", BT_TASK_STACK, NULL, BT_TASK_PRIORITY, NULL, BT_TASK_CORE);
}

// Gamepad mode requested while the Bluetooth memory is released: persist it, the next boot starts the controller.
static void request_after_reboot(void) {
    mode_on = true;
    mode_save();
    reboot_needed = true;
}

void openmbot_gamepad_pair(bool on) {
    if (!started) {
        return;
    }
    if (bt_released) {
        if (on) {
            request_after_reboot();
        }
        return;
    }
    pair_request = on;
    btstack_run_loop_execute_on_main_thread(&pair_registration);
}

void openmbot_gamepad_mode_set(bool on) {
    if (!started) {
        return;
    }
    if (bt_released) {
        if (on) {
            request_after_reboot();
        }
        return;
    }
    mode_request = on;
    btstack_run_loop_execute_on_main_thread(&mode_registration);
}

bool openmbot_gamepad_radio_busy(void) {
    return mode_on && powered;
}

bool openmbot_gamepad_reboot_needed(void) {
    return reboot_needed;
}

bool openmbot_gamepad_bt_released(void) {
    return bt_released;
}

bool openmbot_gamepad_mode_get(void) {
    return mode_on;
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
    health.mode = mode_on;
    health.powered = powered;
    health.radio_changes = radio_changes;
    health.sniff = sniff_active;
    health.coex_wifi = coex_wifi;
    int64_t left_us = pairing_deadline_us - esp_timer_get_time();
    health.pairing_left_s = scan_state == GAMEPAD_SCAN_PAIRING && left_us > 0 ? (uint32_t)((left_us + 999999) / 1000000) : 0;
    portEXIT_CRITICAL(&state_lock);
    bool recent = row.last_us != 0 && esp_timer_get_time() - row.last_us < 2000000;
    health.rate_hz = recent ? row.rate_mhz * 0.001f : 0.0f;
    return health;
}
