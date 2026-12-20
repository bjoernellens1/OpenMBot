/* SPDX-License-Identifier: MIT */
// DualShock 4 over Bluetooth Classic through Bluepad32 on BTstack (docs/GAMEPAD.md). BTstack
// runs in its own task; every callback below runs on it. The report callback and the lease path
// allocate nothing, never log and only take the short spinlock to publish the latest state.

#include <string.h>

#include "esp_timer.h"
#include "esp_system.h"
#include "freertos/FreeRTOS.h"
#include "freertos/idf_additions.h"
#include "freertos/task.h"
#include "esp_bt.h"
#include "esp_wifi.h"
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
#if OPENMBOT_AUDIO
#include "audio.h"
#include "core_state.h"
#endif
#include "gamepad.h"
#include "gamepad_logic.h"
#include "motion.h"
#if OPENMBOT_LINK_TCP
#include "native_link.h"
#include "native_ota.h"
#endif
#if OPENMBOT_POWER
#include "power.h"
#endif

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
#define NVS_KEY_AUTOWAKE "gpawake"
enum { MODE_SAVED_OFF, MODE_SAVED_ON, MODE_SAVED_PAIR_ON_BOOT };

static portMUX_TYPE state_lock = portMUX_INITIALIZER_UNLOCKED;
static openmbot_gamepad_t latest;   // guarded by state_lock
static int64_t latest_us;           // guarded by state_lock
static int64_t last_activity_us;    // guarded by state_lock (connected controller input activity)
static uint32_t drops;              // guarded by state_lock
#if OPENMBOT_AUDIO
static uint16_t skill_presses;      // report edges, consumed by the board task under state_lock
static int64_t cue_us;              // board task update time, guarded by state_lock
#endif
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
static volatile bool auto_wake;                // periodic BT auto-wake polling, default off, persisted in NVS
static volatile bool poll_listening;           // currently inside a short periodic page-scan burst
static volatile uint32_t poll_cycles;          // total periodic wake bursts since boot
static volatile bool powered;                  // HCI working; written under state_lock
static volatile bool sniff_active;             // ACL link in sniff mode; written on the BTstack thread
static volatile uint8_t coex_mode;             // gp_coex_mode_t: wifi, balance, or bt (prioritized when active)

// BTstack thread only.
static gp_machine_t machine;
static uni_hid_device_t *active;
static int64_t previous_report_us;
static bool pairing;
static btstack_timer_source_t watchdog;
static btstack_context_callback_registration_t pair_registration;
static btstack_context_callback_registration_t mode_registration;
static btstack_context_callback_registration_t awake_registration;
static btstack_packet_callback_registration_t hci_registration;
static uint8_t sniff_requests;       // sniff attempts on the current connection
static bool hci_on = true;           // uni_init() powers the HCI on
static int64_t idle_since_us;        // mode on and no controller since then
static volatile bool mode_request;
static volatile bool awake_request;
static gp_poll_t poll_state;
static bool poll_connecting;
static bool has_bonded;
static bool bt_active_coex;          // true while coexistence is prioritizing BT for an active/armed pad

static uint32_t now_ms(void) {
    return (uint32_t)(esp_timer_get_time() / 1000);
}

static void publish_mode(void) {
    portENTER_CRITICAL(&state_lock);
    latest.mode = machine.mode;
    latest.speed_percent = machine.speed_percent;
    latest.steering_sticks = machine.steering_sticks;
    latest.lightbar_rgb = gp_lightbar_rgb(machine.mode);
    latest.connected = machine.mode != GP_DISCONNECTED;
    #if OPENMBOT_AUDIO
    if (!latest.connected) {
        skill_presses = 0;
        latest.cue = GAMEPAD_CUE_NONE;
    }
    #endif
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
    #if OPENMBOT_AUDIO
    const bool first_report = previous_report_us == 0;
    #endif
    bool gap = previous_report_us != 0 && now_us - previous_report_us > GP_STALE_MS * 1000;
    previous_report_us = now_us;

    gp_mode_t before = machine.mode;
    gp_input_t in = {
        .now_ms = t_ms,
        .lx = gp->axis_x, .ly = gp->axis_y, .rx = gp->axis_rx, .r2 = gp->throttle,
        .l1 = (gp->buttons & BUTTON_SHOULDER_L) != 0,
        .r1 = (gp->buttons & BUTTON_SHOULDER_R) != 0,
        .circle = (gp->buttons & BUTTON_B) != 0,
        .ps = (gp->misc_buttons & MISC_BUTTON_SYSTEM) != 0,
        .speed_up = (gp->dpad & DPAD_UP) != 0,
        .speed_down = (gp->dpad & DPAD_DOWN) != 0,
        .one_stick = (gp->dpad & DPAD_LEFT) != 0,
        .two_sticks = (gp->dpad & DPAD_RIGHT) != 0,
        .extra_buttons = ((gp->buttons & ~(BUTTON_SHOULDER_L | BUTTON_SHOULDER_R | BUTTON_B)) != 0)
            || (gp->brake > GP_TRIGGER_IDLE_MIN) || (gp_axis_pm(gp->axis_ry) != 0),
    };
    const bool active_input = gp_input_active(&in);
    gp_output_t out = gp_step(&machine, &in);
    apply_output(&out);

    portENTER_CRITICAL(&state_lock);
    if (active_input) {
        last_activity_us = now_us;
    }
    latest.mode = machine.mode;
    latest.speed_percent = machine.speed_percent;
    latest.steering_sticks = machine.steering_sticks;
    latest.lightbar_rgb = gp_lightbar_rgb(machine.mode);
    latest.connected = true;
    latest.dpad = gp->dpad;
    latest.misc = gp->misc_buttons;
    #if OPENMBOT_AUDIO
    if (!first_report) {
        skill_presses |= (gp->buttons & ~latest.buttons) & (BUTTON_A | BUTTON_X | BUTTON_Y);
    }
    #endif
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
    if ((active_input || machine.mode == GP_ARMED) && !bt_active_coex) {
        bt_active_coex = true;
        esp_coex_preference_set(ESP_COEX_PREFER_BT);
        coex_mode = GP_COEX_BT;
    }
}

static void close_pairing(void);
static void mode_set(bool on, bool persist);
static void mode_save(void);
static void mode_power_on(void);
static void poll_tick(uint32_t t_ms);

static void watchdog_fire(btstack_timer_source_t *timer) {
    if (pairing && esp_timer_get_time() >= pairing_deadline_us) {
        close_pairing();
    }
    if (mode_on && active == NULL && esp_timer_get_time() - idle_since_us >= (int64_t)GAMEPAD_IDLE_OFF_MS * 1000) {
        mode_set(false, true);  // forgotten gamepad mode: give the radio back to Wi-Fi
    }
    if (mode_on && active != NULL && gp_idle_expired(&machine, now_ms())) {
        mode_set(false, true);  // connected controller idle: disarm, disconnect, give radio back to Wi-Fi
    } else if (mode_on && active != NULL && bt_active_coex && !gp_is_active(&machine, now_ms())) {
        // Connected pad went briefly idle (disarmed, >= GP_ACTIVE_COEX_MS): yield BT priority to Wi-Fi.
        bt_active_coex = false;
        const gp_coex_mode_t cm = gp_connected_coex(&machine, sniff_active, now_ms());
        esp_coex_preference_set(cm == GP_COEX_WIFI ? ESP_COEX_PREFER_WIFI : ESP_COEX_PREFER_BALANCE);
        coex_mode = (uint8_t)cm;
    }
    if (gp_timeout(&machine, now_ms())) {
        openmbot_motion_disarm_owner(MOTION_GAMEPAD, MOTION_LINK_LOST);
        publish_mode();
        update_lightbar();
    }
    if (!mode_on && active == NULL && (auto_wake || poll_listening)) {
        poll_tick(now_ms());
    }
    btstack_run_loop_set_timer(timer, WATCHDOG_MS);
    btstack_run_loop_add_timer(timer);
}

// Single place that decides what the radio does (BTstack thread). Connected: no scanning at all and
// a balanced coexistence preference. Pairing window: inquiry (and BLE scan if enabled) plus page scan.
// Bonded but absent: page scan only, ~1 % duty, Wi-Fi preferred (or interlaced during short auto-wake
// bursts). Nothing bonded: not even page scan.
static void apply_radio(void) {
    if ((!mode_on && !poll_listening) || !hci_on || !powered) {
        return;  // powered off: mode_power_off() owns the radio state; the HCI event re-applies on power on
    }
    uint8_t state;
    esp_coex_prefer_t prefer = ESP_COEX_PREFER_WIFI;
    const bd_addr_t *addresses;
    int bonded = 0;
    uni_bt_allowlist_get_all(&addresses, &bonded);
    if (active != NULL) {
        state = GAMEPAD_SCAN_OFF;
        // Connected controller: prioritize Bluetooth while active or armed; yield to Wi-Fi (if sniffing)
        // or balance once idle for GP_ACTIVE_COEX_MS.
        const gp_coex_mode_t cm = gp_connected_coex(&machine, sniff_active, now_ms());
        bt_active_coex = cm == GP_COEX_BT;
        prefer = cm == GP_COEX_BT ? ESP_COEX_PREFER_BT
            : (cm == GP_COEX_WIFI ? ESP_COEX_PREFER_WIFI : ESP_COEX_PREFER_BALANCE);
        uni_bt_stop_scanning_unsafe();
        gap_connectable_control(0);
        gap_discoverable_control(0);
    } else if (pairing) {
        bt_active_coex = false;
        state = GAMEPAD_SCAN_PAIRING;
        prefer = ESP_COEX_PREFER_BALANCE;
        gap_set_page_scan_type(PAGE_SCAN_MODE_INTERLACED);
        gap_connectable_control(1);
        uni_bt_start_scanning_and_autoconnect_unsafe();
    } else if (poll_listening && bonded > 0) {
        bt_active_coex = false;
        // Short 600 ms auto-wake burst: interlaced page scan catches a paging PS controller fast.
        state = GAMEPAD_SCAN_PAGE;
        prefer = ESP_COEX_PREFER_BALANCE;
        uni_bt_stop_scanning_unsafe();
        gap_set_page_scan_type(PAGE_SCAN_MODE_INTERLACED);
        gap_connectable_control(1);
    } else if (bonded > 0) {
        bt_active_coex = false;
        state = GAMEPAD_SCAN_PAGE;
        uni_bt_stop_scanning_unsafe();
        gap_set_page_scan_type(PAGE_SCAN_MODE_STANDARD);
        gap_set_page_scan_activity(PAGE_SCAN_INTERVAL, PAGE_SCAN_WINDOW);
        gap_connectable_control(1);
    } else {
        bt_active_coex = false;
        state = GAMEPAD_SCAN_OFF;
        uni_bt_stop_scanning_unsafe();
        gap_connectable_control(0);
    }
    esp_coex_preference_set(prefer);
    coex_mode = prefer == ESP_COEX_PREFER_BT ? GP_COEX_BT
        : (prefer == ESP_COEX_PREFER_WIFI ? GP_COEX_WIFI : GP_COEX_BALANCE);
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
    has_bonded = total > 0;
    uni_bt_allowlist_set_enabled(has_bonded);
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

static bool save_nvs_u8(const char *key, uint8_t value) {
    nvs_handle_t handle;
    if (nvs_open(NVS_NAMESPACE, NVS_READWRITE, &handle) != ESP_OK) {
        return false;
    }
    bool saved = nvs_set_u8(handle, key, value) == ESP_OK && nvs_commit(handle) == ESP_OK;
    nvs_close(handle);
    return saved;
}

static bool save_mode_value(uint8_t value) {
    nvs_handle_t handle;
    if (nvs_open(NVS_NAMESPACE, NVS_READWRITE, &handle) != ESP_OK) {
        return false;
    }
    bool saved = nvs_set_u8(handle, NVS_KEY_MODE, value) == ESP_OK && nvs_commit(handle) == ESP_OK;
    nvs_close(handle);
    return saved;
}

static void mode_save(void) {
    save_mode_value(mode_on ? MODE_SAVED_ON : MODE_SAVED_OFF);
}

// Gamepad mode off (BTstack thread): drop any controller, power the HCI off (the ESP VHCI transport
// then disables the controller) and give Wi-Fi the whole radio.
static void mode_power_off(void) {
    pairing = false;
    pair_request = false;
    poll_listening = false;
    poll_connecting = false;
    gp_poll_reset(&poll_state, now_ms());
    if (active != NULL) {
        gap_disconnect(active->conn.handle);  // cleanly drop ACL so the pad sleeps right away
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
    coex_mode = GP_COEX_WIFI;
    bt_active_coex = false;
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
        poll_listening = false;
        poll_connecting = false;
        gp_poll_reset(&poll_state, now_ms());
        mode_power_on();
    } else {
        mode_power_off();
    }
}

static void mode_callback(void *context) {
    (void)context;
    mode_set(mode_request, true);
}

static bool poll_wifi_busy(void) {
    #if OPENMBOT_LINK_TCP
    if (openmbot_link_tcp_session_open() || openmbot_ota_fd() >= 0) {
        return true;
    }
    #endif
    wifi_mode_t wmode = WIFI_MODE_NULL;
    if (esp_wifi_get_mode(&wmode) == ESP_OK && (wmode == WIFI_MODE_AP || wmode == WIFI_MODE_APSTA)) {
        return true;  // never contend with maintenance SoftAP setup
    }
    return false;
}

static bool poll_low_power(void) {
    #if OPENMBOT_POWER
    const power_level_t lvl = openmbot_power_level();
    return lvl == POWER_STANDBY || lvl == POWER_DEEP;
    #else
    return false;
    #endif
}

static void poll_tick(uint32_t t_ms) {
    const openmbot_motion_status_t motion = openmbot_motion_status();
    const gp_poll_in_t pin = {
        .now_ms = t_ms,
        .enabled = auto_wake,
        .mode_on = mode_on,
        .connected = active != NULL,
        .bonded = has_bonded,
        .connecting = poll_connecting,
        .wifi_busy = poll_wifi_busy(),
        .motion_busy = motion.owner != 0 || motion.maintenance,
        .low_power = poll_low_power(),
    };
    const gp_poll_act_t act = gp_poll_step(&poll_state, &pin);
    if (act == GP_POLL_WAKE) {
        poll_listening = true;
        poll_connecting = false;
        portENTER_CRITICAL(&state_lock);
        poll_cycles = poll_state.wake_cycles;
        portEXIT_CRITICAL(&state_lock);
        mode_power_on();
    } else if (act == GP_POLL_SLEEP) {
        poll_listening = false;
        poll_connecting = false;
        mode_power_off();
    }
}

static void awake_callback(void *context) {
    (void)context;
    const bool on = awake_request;
    auto_wake = on;
    save_nvs_u8(NVS_KEY_AUTOWAKE, on ? 1 : 0);
    if (!on && poll_listening && !mode_on) {
        poll_listening = false;
        poll_connecting = false;
        gp_poll_reset(&poll_state, now_ms());
        mode_power_off();
    } else if (on && !mode_on && active == NULL) {
        gp_poll_reset(&poll_state, now_ms());
    }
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
    has_bonded = total > 0;
    uni_bt_allowlist_set_enabled(has_bonded);
    idle_since_us = esp_timer_get_time();
    gp_poll_reset(&poll_state, now_ms());
    if (pair_request) {
        set_pairing(NULL);
    } else if (mode_on) {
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
    if (poll_listening) {
        poll_connecting = true;  // hold the wake burst open while L2CAP/HID finishes
    }
}

static uni_error_t platform_on_device_ready(uni_hid_device_t *d) {
    if (active != NULL) {
        return UNI_ERROR_IGNORE_DEVICE;  // one controller only
    }
    if (pairing) {
        // The controller that completes pairing replaces the stored one.
        uni_bt_allowlist_remove_all();
        uni_bt_allowlist_add_addr(d->conn.btaddr);
        has_bonded = true;
        uni_bt_allowlist_set_enabled(true);
        pairing = false;
        pair_request = false;
    } else if (!uni_bt_allowlist_is_enabled() || !uni_bt_allowlist_is_allowed_addr(d->conn.btaddr)) {
        return UNI_ERROR_IGNORE_DEVICE;  // never paired through gamepad_pair(True)
    }
    if (poll_listening) {
        // Auto-wake caught a paging controller: promote to active session in RAM (returns to auto-wake on idle).
        mode_on = true;
        poll_listening = false;
        poll_connecting = false;
        gp_poll_reset(&poll_state, now_ms());
    }
    active = d;
    sniff_active = false;
    sniff_requests = 0;
    drivers_set_present(DRV_GAMEPAD, true, 0, 0);
    previous_report_us = 0;
    portENTER_CRITICAL(&state_lock);
    last_activity_us = esp_timer_get_time();
    portEXIT_CRITICAL(&state_lock);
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
    uint8_t stored_awake = 0;
    if (nvs_open(NVS_NAMESPACE, NVS_READONLY, &handle) == ESP_OK) {
        nvs_get_u8(handle, NVS_KEY_MODE, &stored);
        nvs_get_u8(handle, NVS_KEY_AUTOWAKE, &stored_awake);
        nvs_close(handle);
    }
    mode_on = stored != MODE_SAVED_OFF;
    auto_wake = stored_awake != 0;
    // Consume the request before opening discovery. A reboot during pairing must return
    // to the bonded-controller mode, never reopen pairing without a local request.
    pair_request = stored == MODE_SAVED_PAIR_ON_BOOT && save_mode_value(MODE_SAVED_ON);
    drivers_set_present(DRV_GAMEPAD, false, 0, 0);
    if (!mode_on && !auto_wake) {
        bt_released = esp_bt_controller_mem_release(ESP_BT_MODE_BTDM) == ESP_OK;
        if (bt_released) {
            return;  // no BTstack task, no controller: gamepad mode needs a reboot to start it
        }
    }
    pair_registration.callback = set_pairing;
    mode_registration.callback = mode_callback;
    awake_registration.callback = awake_callback;
    xTaskCreatePinnedToCore(bt_task, "core_gamepad", BT_TASK_STACK, NULL, BT_TASK_PRIORITY, NULL, BT_TASK_CORE);
}

// Gamepad mode requested while the Bluetooth memory is released: persist it, the next boot starts the controller.
static void request_after_reboot(bool pair) {
    if (save_mode_value(pair ? MODE_SAVED_PAIR_ON_BOOT : MODE_SAVED_ON)) {
        mode_on = true;
        reboot_needed = true;
    }
}

void openmbot_gamepad_pair(bool on) {
    if (!started) {
        return;
    }
    if (bt_released) {
        if (on) {
            request_after_reboot(true);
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
            request_after_reboot(false);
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

void openmbot_gamepad_auto_wake_set(bool on) {
    if (!started) {
        return;
    }
    if (bt_released) {
        if (save_nvs_u8(NVS_KEY_AUTOWAKE, on ? 1 : 0)) {
            auto_wake = on;
            if (on) {
                reboot_needed = true;
            }
        }
        return;
    }
    awake_request = on;
    btstack_run_loop_execute_on_main_thread(&awake_registration);
}

bool openmbot_gamepad_auto_wake_get(void) {
    return auto_wake;
}

#if OPENMBOT_AUDIO
static void panel_feedback(void) {
    static bool was_on, was_pairing, was_connected;
    static uint8_t last_mode, last_speed, last_sticks;
    const bool is_pairing = openmbot_gamepad_pairing_left_s() > 0;
    openmbot_gamepad_t pad;
    const bool connected = openmbot_gamepad_read(&pad);
    portENTER_CRITICAL(&state_lock);
    const uint16_t pressed = skill_presses;
    skill_presses = 0;
    portEXIT_CRITICAL(&state_lock);
    if (is_pairing && !was_pairing) {
        openmbot_audio_cue(520, 1050, 130, 35);
    } else if (connected != was_connected) {
        openmbot_audio_cue(connected ? 740 : 520, connected ? 1100 : 310, 100, 35);
    } else if (!is_pairing && was_pairing) {
        openmbot_audio_cue(550, 350, 100, 35);
    } else if (connected && pad.mode != last_mode) {
        const bool armed = pad.mode == GP_ARMED;
        openmbot_audio_cue(armed ? 820 : 660, armed ? 1350 : 360, 110, 35);
    } else if (connected && pad.speed_percent != last_speed) {
        openmbot_audio_cue(350 + 6 * pad.speed_percent, 0, 65, 35);
    } else if (connected && pad.steering_sticks != last_sticks) {
        openmbot_audio_cue(720, 0, 75, 35);
        if (pad.steering_sticks == GP_TWO_STICKS) {
            openmbot_audio_cue(1100, 0, 75, 35);
        }
    } else if (mode_on != was_on) {
        openmbot_audio_cue(mode_on ? 500 : 600, mode_on ? 800 : 340, 90, 35);
    }
    uint8_t cue = GAMEPAD_CUE_NONE;
    if (connected && (pressed & BUTTON_X)) {
        cue = GAMEPAD_CUE_HORN;
        openmbot_audio_cue(680, 510, 210, 100);  // Square: horn
    } else if (connected && (pressed & BUTTON_A)) {
        cue = GAMEPAD_CUE_HELLO;
        openmbot_audio_cue(600, 1250, 150, 35); // Cross: greeting
    } else if (connected && (pressed & BUTTON_Y)) {
        cue = GAMEPAD_CUE_SONAR;
        core_sample_t sonar;
        openmbot_core_snapshot(MBUILD_SONAR, 1, &sonar);
        const int64_t now = esp_timer_get_time();
        if (sonar.result == MBUILD_SAMPLE && sonar.receipt_us <= now && now - sonar.receipt_us <= 250000
                && openmbot_core_sample_current(MBUILD_SONAR, &sonar, now)) {
            const int32_t mm = sonar.wire_value;
            const int32_t range = mm < 100 ? 100 : (mm > 1000 ? 1000 : mm);
            openmbot_audio_cue(1300 - range, 0, 125, 35);  // Triangle: nearer objects sound higher
        } else {
            openmbot_audio_cue(350, 200, 125, 35);
        }
    }
    if (cue != GAMEPAD_CUE_NONE) {
        const int64_t now = esp_timer_get_time();
        portENTER_CRITICAL(&state_lock);
        if (latest.connected) {
            latest.cue = cue;
            cue_us = now;
        }
        portEXIT_CRITICAL(&state_lock);
    }
    was_on = mode_on;
    was_pairing = is_pairing;
    was_connected = connected;
    last_mode = connected ? pad.mode : GP_DISCONNECTED;
    last_speed = connected ? pad.speed_percent : 0;
    last_sticks = connected ? pad.steering_sticks : 0;
}
#endif

void openmbot_gamepad_panel(bool valid, uint8_t buttons, uint32_t now_ms) {
    if (!started) {
        return;
    }
    static gp_panel_t panel;
    const gp_panel_action_t action = gp_panel_step(&panel, valid, buttons, now_ms);
    openmbot_motion_status_t motion = openmbot_motion_status();
    if (action != GP_PANEL_NONE && motion.owner == 0 && !motion.maintenance) {
        if (action == GP_PANEL_OFF) {
            openmbot_gamepad_mode_set(false);
        } else if (bt_released) {
            #if OPENMBOT_LINK_TCP
            bool pending;
            char label[OPENMBOT_OTA_LABEL_MAX + 1];
            openmbot_ota_state(label, &pending);
            if (pending) {
                return;  // do not roll back an unconfirmed update
            }
            #endif
            if (openmbot_motion_try_maintenance()) {
                request_after_reboot(action == GP_PANEL_PAIR);
                if (reboot_needed) {
                    esp_restart();
                }
                openmbot_motion_set_maintenance(false);
            }
        } else if (action == GP_PANEL_PAIR) {
            openmbot_gamepad_pair(true);
        } else if (!mode_on) {
            openmbot_gamepad_mode_set(true);
        }
    }
    #if OPENMBOT_AUDIO
    if (!motion.maintenance) {
        panel_feedback();
    }
    #endif
}

bool openmbot_gamepad_read(openmbot_gamepad_t *out) {
    portENTER_CRITICAL(&state_lock);
    *out = latest;
    int64_t at = latest_us;
    #if OPENMBOT_AUDIO
    int64_t cue_at = cue_us;
    #endif
    portEXIT_CRITICAL(&state_lock);
    const int64_t now = esp_timer_get_time();
    out->age_ms = at ? (uint32_t)((now - at) / 1000) : 0;
    #if OPENMBOT_AUDIO
    if (now - cue_at >= 1500000) {
        out->cue = GAMEPAD_CUE_NONE;
    }
    #endif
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
    health.coex_mode = coex_mode;
    health.auto_wake = auto_wake;
    health.poll_listening = poll_listening;
    health.poll_cycles = poll_cycles;
    int64_t now_us = esp_timer_get_time();
    health.idle_s = (latest.connected && last_activity_us > 0 && now_us > last_activity_us)
        ? (uint32_t)((now_us - last_activity_us) / 1000000) : 0;
    int64_t left_us = pairing_deadline_us - now_us;
    health.pairing_left_s = scan_state == GAMEPAD_SCAN_PAIRING && left_us > 0 ? (uint32_t)((left_us + 999999) / 1000000) : 0;
    portEXIT_CRITICAL(&state_lock);
    bool recent = row.last_us != 0 && esp_timer_get_time() - row.last_us < 2000000;
    health.rate_hz = recent ? row.rate_mhz * 0.001f : 0.0f;
    return health;
}
