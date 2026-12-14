/* SPDX-License-Identifier: MIT */
// DualShock 4 over Bluetooth Classic through ESP-IDF's own Bluedroid HID host (Apache-2.0,
// docs/GAMEPAD-STACKS.md). Same public API and the same gamepad_logic.h rules as gamepad.c (Bluepad32).
//
// Threads: Bluedroid delivers GAP and HID host callbacks on its BTC task. They only parse, publish
// and notify; every call that configures the radio, sends reports or powers the stack runs on the
// "core_gamepad" task, which also owns the watchdog. The input report callback allocates nothing,
// never logs and takes only the short spinlock.

#include <string.h>

#include "esp_bt.h"
#include "esp_bt_defs.h"
#include "esp_bt_main.h"
#include "esp_coexist.h"
#include "esp_gap_bt_api.h"
#include "esp_hidh_api.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/idf_additions.h"
#include "freertos/task.h"
#include "nvs.h"
#include "nvs_flash.h"

#include "drivers.h"
#include "ds4_report.h"
#include "gamepad.h"
#include "gamepad_logic.h"
#include "motion.h"

#define GP_TASK_STACK 4096
#define GP_TASK_PRIORITY 4
#define GP_TASK_CORE 0
#define WATCHDOG_MS 50
// Radio duty (docs/GAMEPAD.md "Cost and coexistence"): inquiry only inside a pairing window,
// otherwise page scan alone. Bluedroid's default page scan is the same ~1 % duty as the Bluepad32
// build (BTM_DEFAULT_CONN_INTERVAL 0x0800, BTM_DEFAULT_CONN_WINDOW 0x0012, bt_target.h).
#define PAIRING_WINDOW_MS 60000
#define DISCOVERY_LEN 10  // inquiry length in 1.28 s units
// Gamepad mode (docs/GAMEPAD.md): the Bluetooth controller is powered off unless the mode is on, so Wi-Fi
// owns the radio by default. The mode persists in NVS and falls back to off when no controller shows up.
#define GAMEPAD_IDLE_OFF_MS 600000  // 10 min with the mode on and no controller connected
#define NVS_NAMESPACE "openmbot"
#define NVS_KEY_MODE "gpmode"
#define HID_INIT_WAIT_MS 2000
#define MAX_BONDS 8
#define COD_MAJOR_MASK 0x1F00
#define COD_MAJOR_PERIPHERAL 0x0500
#define COD_MINOR_MASK 0x00FC
#define COD_MINOR_JOYSTICK 0x04
#define COD_MINOR_GAMEPAD 0x08

// Task notification bits: callbacks and API calls only set these.
enum {
    EV_MODE = 1u << 0,
    EV_PAIR = 1u << 1,
    EV_RADIO = 1u << 2,    // re-apply the radio policy (discovery ended, bonds changed, link state changed)
    EV_CONNECT = 1u << 3,  // inquiry found a controller: connect to connect_addr
    EV_LINK_UP = 1u << 4,  // controller opened: switch it to full reports, set lightbar
    EV_LIGHTBAR = 1u << 5, // machine mode changed: refresh lightbar
    EV_REJECT = 1u << 6,   // an unknown device opened the HID link: drop it
};

static portMUX_TYPE state_lock = portMUX_INITIALIZER_UNLOCKED;
static openmbot_gamepad_t latest;   // guarded by state_lock
static int64_t latest_us;           // guarded by state_lock
static uint32_t drops;              // guarded by state_lock
static gp_machine_t machine;        // guarded by state_lock
static bool linked;                 // guarded by state_lock: a controller is connected
static esp_bd_addr_t linked_addr;   // guarded by state_lock
static esp_bd_addr_t connect_addr;  // guarded by state_lock: candidate found by inquiry
static esp_bd_addr_t reject_addr;   // guarded by state_lock
static esp_bd_addr_t bond_addr;     // guarded by state_lock: the one stored controller
static bool bond_valid;             // guarded by state_lock
static uint8_t scan_state = GAMEPAD_SCAN_OFF;  // guarded by state_lock
static int64_t pairing_deadline_us;            // guarded by state_lock
static uint32_t radio_changes;                 // guarded by state_lock
static int64_t previous_report_us;              // report callback only
static bool started;
static TaskHandle_t task;
static volatile bool pair_request;
static volatile bool mode_request;
static volatile bool mode_on;       // gamepad mode, default off, persisted in NVS
static volatile bool powered;       // controller and Bluedroid working; written under state_lock
static volatile bool sniff_active;  // ACL link in sniff mode
static volatile bool coex_wifi;     // last coexistence preference was Wi-Fi
static volatile bool pairing;       // written on the gamepad task only
static volatile bool discovering;   // inquiry running
static volatile bool connecting;    // outgoing HID connect in progress
static volatile bool hid_ready;     // ESP_HIDH_INIT_EVT seen
static volatile bool hid_gone;      // ESP_HIDH_DEINIT_EVT seen
static int64_t idle_since_us;       // gamepad task only: mode on and no controller since then

static uint32_t now_ms(void) {
    return (uint32_t)(esp_timer_get_time() / 1000);
}

static void notify(uint32_t bits) {
    if (task != NULL) {
        xTaskNotify(task, bits, eSetBits);
    }
}

static void publish_mode_locked(void) {
    latest.mode = machine.mode;
    latest.connected = machine.mode != GP_DISCONNECTED;
}

// Lease path: map one machine output onto the motion authority. Same rules as gamepad.c.
static void machine_disarm(void) {
    portENTER_CRITICAL(&state_lock);
    gp_disarm(&machine);
    publish_mode_locked();
    portEXIT_CRITICAL(&state_lock);
    notify(EV_LIGHTBAR);
}

static void apply_output(const gp_output_t *out) {
    switch (out->action) {
    case GP_ACT_ARMED:
        // Never take ownership while another owner is armed.
        if (!openmbot_motion_arm(MOTION_GAMEPAD)) {
            machine_disarm();
        }
        break;
    case GP_ACT_DRIVE: {
        openmbot_motion_status_t status = openmbot_motion_status();
        if (status.owner != MOTION_GAMEPAD && !openmbot_motion_arm(MOTION_GAMEPAD)) {
            machine_disarm();
            break;
        }
        if (!openmbot_motion_drive(MOTION_GAMEPAD, out->linear_mm_s, out->angular_mrad_s, GP_LEASE_MS)) {
            // The authority refused (stale encoders, lease lost): stand down rather than retry blind.
            openmbot_motion_disarm_owner(MOTION_GAMEPAD, MOTION_LINK_LOST);
            machine_disarm();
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

// Input report callback (BTC task): parse, step the shared state machine, publish.
static void on_report(const uint8_t *data, uint16_t len) {
    ds4_input_t pad;
    if (ds4_parse_input(data, len, &pad) == 0) {
        return;
    }
    int64_t now_us = esp_timer_get_time();
    uint32_t t_ms = (uint32_t)(now_us / 1000);
    bool gap = previous_report_us != 0 && now_us - previous_report_us > GP_STALE_MS * 1000;
    previous_report_us = now_us;

    gp_input_t in = {
        .now_ms = t_ms,
        .ly = pad.ly, .rx = pad.rx, .r2 = pad.r2,
        .l1 = (pad.buttons & DS4_BTN_L1) != 0,
        .r1 = (pad.buttons & DS4_BTN_R1) != 0,
        .circle = (pad.buttons & DS4_BTN_CIRCLE) != 0,
        .ps = (pad.misc & DS4_MISC_PS) != 0,
    };
    portENTER_CRITICAL(&state_lock);
    gp_mode_t before = machine.mode;
    gp_output_t out = gp_step(&machine, &in);
    latest.mode = machine.mode;
    latest.connected = machine.mode != GP_DISCONNECTED;
    latest.dpad = pad.dpad;
    latest.misc = pad.misc;
    latest.buttons = pad.buttons;
    latest.lx = pad.lx;
    latest.ly = pad.ly;
    latest.rx = pad.rx;
    latest.ry = pad.ry;
    latest.l2 = pad.l2;
    latest.r2 = pad.r2;
    latest_us = now_us;
    if (gap) {
        ++drops;
    }
    gp_mode_t after = machine.mode;
    portEXIT_CRITICAL(&state_lock);
    apply_output(&out);
    drivers_note_ok(DRV_GAMEPAD, now_us);
    if (after != before) {
        notify(EV_LIGHTBAR);
    }
}

// --- controller link state (BTC task) ---------------------------------------------------------------

static bool addr_equal(const uint8_t *a, const uint8_t *b) {
    return memcmp(a, b, ESP_BD_ADDR_LEN) == 0;
}

static void link_up(const uint8_t *addr) {
    bool allowed;
    portENTER_CRITICAL(&state_lock);
    allowed = !linked && (pairing || (bond_valid && addr_equal(bond_addr, addr)));
    if (allowed) {
        linked = true;
        memcpy(linked_addr, addr, ESP_BD_ADDR_LEN);
        sniff_active = false;
        previous_report_us = 0;
        gp_connect(&machine, now_ms());
        publish_mode_locked();
    } else {
        memcpy(reject_addr, addr, ESP_BD_ADDR_LEN);
    }
    portEXIT_CRITICAL(&state_lock);
    connecting = false;
    if (allowed) {
        drivers_set_present(DRV_GAMEPAD, true, 0, 0);
        notify(EV_LINK_UP | EV_RADIO);
    } else {
        notify(EV_REJECT);  // never paired through gamepad_pair(True)
    }
}

static void link_down(void) {
    bool was;
    portENTER_CRITICAL(&state_lock);
    was = linked;
    linked = false;
    sniff_active = false;
    gp_disconnect(&machine);
    publish_mode_locked();
    portEXIT_CRITICAL(&state_lock);
    connecting = false;
    if (was) {
        openmbot_motion_disarm_owner(MOTION_GAMEPAD, MOTION_LINK_LOST);
        drivers_set_present(DRV_GAMEPAD, false, 0, 0);
    }
    notify(EV_RADIO);
}

static void hidh_event(esp_hidh_cb_event_t event, esp_hidh_cb_param_t *param) {
    switch (event) {
    case ESP_HIDH_INIT_EVT:
        hid_ready = param->init.status == ESP_HIDH_OK;
        break;
    case ESP_HIDH_DEINIT_EVT:
        hid_gone = true;
        break;
    case ESP_HIDH_OPEN_EVT:
        if (param->open.status == ESP_HIDH_OK && param->open.conn_status == ESP_HIDH_CONN_STATE_CONNECTED) {
            link_up(param->open.bd_addr);
        } else {
            connecting = false;
            notify(EV_RADIO);
        }
        break;
    case ESP_HIDH_CLOSE_EVT:
    case ESP_HIDH_VC_UNPLUG_EVT:
        link_down();
        break;
    case ESP_HIDH_DATA_IND_EVT:
        if (param->data_ind.data != NULL) {
            on_report(param->data_ind.data, param->data_ind.len);
        }
        break;
    default:
        break;
    }
}

static void gap_event(esp_bt_gap_cb_event_t event, esp_bt_gap_cb_param_t *param) {
    switch (event) {
    case ESP_BT_GAP_DISC_RES_EVT: {
        if (!pairing || connecting) {
            break;
        }
        for (int i = 0; i < param->disc_res.num_prop; ++i) {
            const esp_bt_gap_dev_prop_t *prop = &param->disc_res.prop[i];
            if (prop->type != ESP_BT_GAP_DEV_PROP_COD || prop->len != sizeof(uint32_t)) {
                continue;
            }
            uint32_t cod = *(uint32_t *)prop->val;
            uint32_t minor = cod & COD_MINOR_MASK;
            if ((cod & COD_MAJOR_MASK) != COD_MAJOR_PERIPHERAL ||
                (minor != COD_MINOR_GAMEPAD && minor != COD_MINOR_JOYSTICK)) {
                continue;  // peripherals of the gamepad and joystick classes only
            }
            portENTER_CRITICAL(&state_lock);
            memcpy(connect_addr, param->disc_res.bda, ESP_BD_ADDR_LEN);
            portEXIT_CRITICAL(&state_lock);
            connecting = true;
            notify(EV_CONNECT);
            break;
        }
        break;
    }
    case ESP_BT_GAP_DISC_STATE_CHANGED_EVT:
        discovering = param->disc_st_chg.state == ESP_BT_GAP_DISCOVERY_STARTED;
        if (!discovering) {
            notify(EV_RADIO);  // window still open: inquire again
        }
        break;
    case ESP_BT_GAP_PIN_REQ_EVT: {
        // Legacy pairing (older DS4 firmware): PIN 0000, only inside the pairing window.
        esp_bt_pin_code_t pin = {'0', '0', '0', '0'};
        esp_bt_gap_pin_reply(param->pin_req.bda, pairing, 4, pin);
        break;
    }
    case ESP_BT_GAP_CFM_REQ_EVT:
        esp_bt_gap_ssp_confirm_reply(param->cfm_req.bda, pairing);  // just works
        break;
    case ESP_BT_GAP_AUTH_CMPL_EVT:
        notify(EV_RADIO);  // bond list may have changed
        break;
    case ESP_BT_GAP_MODE_CHG_EVT: {
        bool match;
        portENTER_CRITICAL(&state_lock);
        match = linked && addr_equal(linked_addr, param->mode_chg.bda);
        portEXIT_CRITICAL(&state_lock);
        if (match) {
            bool sniffing = param->mode_chg.mode == ESP_BT_PM_MD_SNIFF;
            if (sniffing != sniff_active) {
                sniff_active = sniffing;
                notify(EV_RADIO);
            }
        }
        break;
    }
    default:
        break;
    }
}

// --- gamepad task: radio policy, power, output reports ----------------------------------------------

static void bonds_refresh(void) {
    esp_bd_addr_t list[MAX_BONDS];
    int count = MAX_BONDS;
    if (esp_bt_gap_get_bond_device_list(&count, list) != ESP_OK) {
        count = 0;
    }
    portENTER_CRITICAL(&state_lock);
    bool keep = false;
    if (count > 0) {
        // One controller only: keep the one already connected, else the first.
        int pick = 0;
        for (int i = 0; i < count; ++i) {
            if (linked && addr_equal(linked_addr, list[i])) {
                pick = i;
            }
        }
        memcpy(bond_addr, list[pick], ESP_BD_ADDR_LEN);
        keep = true;
    }
    bond_valid = keep;
    portEXIT_CRITICAL(&state_lock);
    for (int i = 0; i < count; ++i) {
        if (!(keep && addr_equal(bond_addr, list[i]))) {
            esp_bt_gap_remove_bond_device(list[i]);
        }
    }
}

// The stored controller must be known to the HID host before it can connect to us (PS button).
static void hid_register_bond(void) {
    esp_bd_addr_t addr;
    bool valid;
    portENTER_CRITICAL(&state_lock);
    valid = bond_valid;
    memcpy(addr, bond_addr, ESP_BD_ADDR_LEN);
    portEXIT_CRITICAL(&state_lock);
    if (!valid) {
        return;
    }
    static esp_hidh_hid_info_t info;  // descriptor omitted: reports are parsed here, not by the stack
    memset(&info, 0, sizeof(info));
    info.attr_mask = ESP_HIDH_DEV_ATTR_VIRTUAL_CABLE | ESP_HIDH_DEV_ATTR_RECONNECT_INITIATE;
    info.sub_class = COD_MINOR_GAMEPAD;
    info.app_id = ESP_HIDH_APP_ID_GAMEPAD;
    info.vendor_id = 0x054C;
    info.product_id = 0x05C4;
    info.version = 0x0100;
    esp_bt_hid_host_set_info(addr, &info);
}

// Single place that decides what the radio does (gamepad task). Connected: no scanning at all and a
// balanced coexistence preference unless sniff is confirmed. Pairing window: inquiry plus page scan.
// Bonded but absent: page scan only, ~1 % duty, Wi-Fi preferred. Nothing bonded: not even page scan.
static void apply_radio(void) {
    if (!mode_on || !powered) {
        return;  // powered off: mode_power_off() owns the radio state
    }
    uint8_t state;
    esp_coex_prefer_t prefer = ESP_COEX_PREFER_WIFI;
    bool bonded;
    bool active;
    portENTER_CRITICAL(&state_lock);
    bonded = bond_valid;
    active = linked;
    portEXIT_CRITICAL(&state_lock);
    if (active) {
        state = GAMEPAD_SCAN_OFF;
        // Sniffing at <= 100 Hz needs little airtime and tolerates a missed anchor (baseband retransmits,
        // lease expiry is independent), so Wi-Fi wins conflicts; without sniff keep the link stable.
        prefer = (GP_COEX_SNIFF_WIFI && sniff_active) ? ESP_COEX_PREFER_WIFI : ESP_COEX_PREFER_BALANCE;
        if (discovering) {
            esp_bt_gap_cancel_discovery();
        }
        esp_bt_gap_set_scan_mode(ESP_BT_NON_CONNECTABLE, ESP_BT_NON_DISCOVERABLE);
    } else if (pairing) {
        state = GAMEPAD_SCAN_PAIRING;
        prefer = ESP_COEX_PREFER_BALANCE;
        esp_bt_gap_set_scan_mode(ESP_BT_CONNECTABLE, ESP_BT_NON_DISCOVERABLE);
        if (!discovering && !connecting) {
            esp_bt_gap_start_discovery(ESP_BT_INQ_MODE_GENERAL_INQUIRY, DISCOVERY_LEN, 0);
        }
    } else if (bonded) {
        state = GAMEPAD_SCAN_PAGE;
        if (discovering) {
            esp_bt_gap_cancel_discovery();
        }
        esp_bt_gap_set_scan_mode(ESP_BT_CONNECTABLE, ESP_BT_NON_DISCOVERABLE);
    } else {
        state = GAMEPAD_SCAN_OFF;
        if (discovering) {
            esp_bt_gap_cancel_discovery();
        }
        esp_bt_gap_set_scan_mode(ESP_BT_NON_CONNECTABLE, ESP_BT_NON_DISCOVERABLE);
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

// Lightbar: green armed, amber connected. Also pins the report interval (the controller resets it
// unless every output report repeats it) and starts the full 0x11 reports. Runs on mode changes only.
static void send_output(void) {
    esp_bd_addr_t addr;
    bool active;
    gp_mode_t mode;
    portENTER_CRITICAL(&state_lock);
    active = linked;
    mode = machine.mode;
    memcpy(addr, linked_addr, ESP_BD_ADDR_LEN);
    portEXIT_CRITICAL(&state_lock);
    if (!active) {
        return;
    }
    static uint8_t report[DS4_OUTPUT_LEN];
    uint8_t flags = gp_ds4_poll_flags(GP_DS4_POLL_MS);
    if (mode == GP_ARMED) {
        ds4_build_output(report, flags, 0, 255, 0, 0, 0);
    } else {
        ds4_build_output(report, flags, 255, 120, 0, 0, 0);
    }
    esp_bt_hid_host_send_data(addr, report, sizeof(report));
}

static void mode_save(void) {
    nvs_handle_t handle;
    if (nvs_open(NVS_NAMESPACE, NVS_READWRITE, &handle) == ESP_OK) {
        nvs_set_u8(handle, NVS_KEY_MODE, mode_on ? 1 : 0);
        nvs_commit(handle);
        nvs_close(handle);
    }
}

static bool wait_flag(volatile bool *flag, int ms) {
    for (int waited = 0; !*flag && waited < ms; waited += 10) {
        vTaskDelay(pdMS_TO_TICKS(10));
    }
    return *flag;
}

// Gamepad mode off: drop any controller, tear Bluedroid and the controller down and give Wi-Fi the
// whole radio. Unlike the BTstack build the controller memory is released by the deinit.
static void mode_power_off(void) {
    pairing = false;
    pair_request = false;
    bool was_linked;
    portENTER_CRITICAL(&state_lock);
    was_linked = linked;
    portEXIT_CRITICAL(&state_lock);
    if (was_linked) {
        link_down();
    }
    if (powered) {
        hid_gone = false;
        if (esp_bt_hid_host_deinit() == ESP_OK) {
            wait_flag(&hid_gone, HID_INIT_WAIT_MS);
        }
        esp_bluedroid_disable();
        esp_bluedroid_deinit();
        esp_bt_controller_disable();
        esp_bt_controller_deinit();
    }
    hid_ready = false;
    discovering = false;
    connecting = false;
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

// Gamepad mode on: controller (Classic only), Bluedroid, GAP and HID host; then the radio policy.
static bool stack_up(void) {
    esp_bt_controller_config_t cfg = BT_CONTROLLER_INIT_CONFIG_DEFAULT();
    if (esp_bt_controller_init(&cfg) != ESP_OK) {
        return false;
    }
    if (esp_bt_controller_enable(ESP_BT_MODE_CLASSIC_BT) != ESP_OK) {
        esp_bt_controller_deinit();
        return false;
    }
    if (esp_bluedroid_init() != ESP_OK || esp_bluedroid_enable() != ESP_OK) {
        esp_bluedroid_deinit();
        esp_bt_controller_disable();
        esp_bt_controller_deinit();
        return false;
    }
    esp_bt_gap_register_callback(gap_event);
    esp_bt_hid_host_register_callback(hidh_event);
    hid_ready = false;
    esp_bt_hid_host_init();
    // Just works SSP (a DS4 has no display) plus a fixed legacy PIN for older firmware.
    esp_bt_io_cap_t io = ESP_BT_IO_CAP_NONE;
    esp_bt_gap_set_security_param(ESP_BT_SP_IOCAP_MODE, &io, sizeof(io));
    esp_bt_pin_code_t pin = {'0', '0', '0', '0'};
    esp_bt_gap_set_pin(ESP_BT_PIN_TYPE_FIXED, 4, pin);
    esp_bt_gap_set_device_name("OpenMBot");
    wait_flag(&hid_ready, HID_INIT_WAIT_MS);
    return true;
}

static void mode_power_on(void) {
    idle_since_us = esp_timer_get_time();
    if (powered) {
        return;
    }
    if (!stack_up()) {
        mode_on = false;  // controller or heap unavailable: stay a Wi-Fi-only robot
        return;
    }
    portENTER_CRITICAL(&state_lock);
    powered = true;
    portEXIT_CRITICAL(&state_lock);
    bonds_refresh();
    hid_register_bond();
    apply_radio();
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
        if (!mode_on) {
            mode_save();  // power on failed: do not come back up in a failing mode
        }
    } else {
        mode_power_off();
    }
}

static void close_pairing(void) {
    pairing = false;
    pair_request = false;
    if (discovering) {
        esp_bt_gap_cancel_discovery();
    }
    apply_radio();  // closing the window without a new controller restores the stored one
}

static void set_pairing(void) {
    bool linked_now;
    portENTER_CRITICAL(&state_lock);
    linked_now = linked;
    portEXIT_CRITICAL(&state_lock);
    if (pair_request && !linked_now) {
        if (!mode_on) {
            mode_set(true, true);  // pairing turns gamepad mode on and leaves it on
        }
        if (!powered) {
            return;
        }
        pairing = true;
        portENTER_CRITICAL(&state_lock);
        pairing_deadline_us = esp_timer_get_time() + (int64_t)PAIRING_WINDOW_MS * 1000;
        portEXIT_CRITICAL(&state_lock);
        apply_radio();
    } else {
        close_pairing();
    }
}

// Pairing succeeded: the connected controller replaces the stored one.
static void adopt_linked_controller(void) {
    portENTER_CRITICAL(&state_lock);
    memcpy(bond_addr, linked_addr, ESP_BD_ADDR_LEN);
    bond_valid = true;
    portEXIT_CRITICAL(&state_lock);
    bonds_refresh();  // removes every other bond
}

static void watchdog_fire(void) {
    int64_t now_us = esp_timer_get_time();
    if (pairing && now_us >= pairing_deadline_us) {
        close_pairing();
    }
    bool silent;
    portENTER_CRITICAL(&state_lock);
    silent = !linked;
    portEXIT_CRITICAL(&state_lock);
    if (!silent) {
        idle_since_us = now_us;  // idle time counts from the last connected controller
    }
    if (mode_on && silent && now_us - idle_since_us >= (int64_t)GAMEPAD_IDLE_OFF_MS * 1000) {
        mode_set(false, true);  // forgotten gamepad mode: give the radio back to Wi-Fi
    }
    bool fired;
    portENTER_CRITICAL(&state_lock);
    fired = gp_timeout(&machine, now_ms());
    if (fired) {
        publish_mode_locked();
    }
    portEXIT_CRITICAL(&state_lock);
    if (fired) {
        openmbot_motion_disarm_owner(MOTION_GAMEPAD, MOTION_LINK_LOST);
        send_output();
    }
}

static void handle_events(uint32_t bits) {
    if (bits & EV_MODE) {
        mode_set(mode_request, true);
    }
    if (bits & EV_PAIR) {
        set_pairing();
    }
    if (bits & EV_CONNECT) {
        esp_bd_addr_t addr;
        portENTER_CRITICAL(&state_lock);
        memcpy(addr, connect_addr, ESP_BD_ADDR_LEN);
        portEXIT_CRITICAL(&state_lock);
        if (pairing && powered) {
            if (discovering) {
                esp_bt_gap_cancel_discovery();
            }
            if (esp_bt_hid_host_connect(addr) != ESP_OK) {
                connecting = false;
            }
        } else {
            connecting = false;
        }
    }
    if (bits & EV_REJECT) {
        esp_bd_addr_t addr;
        portENTER_CRITICAL(&state_lock);
        memcpy(addr, reject_addr, ESP_BD_ADDR_LEN);
        portEXIT_CRITICAL(&state_lock);
        esp_bt_hid_host_disconnect(addr);
        esp_bt_gap_remove_bond_device(addr);
    }
    if (bits & EV_LINK_UP) {
        if (pairing) {
            adopt_linked_controller();
            pairing = false;
            pair_request = false;
        }
        send_output();
        // Some controllers only start the full reports after the calibration feature report is read.
        esp_bd_addr_t addr;
        portENTER_CRITICAL(&state_lock);
        memcpy(addr, linked_addr, ESP_BD_ADDR_LEN);
        portEXIT_CRITICAL(&state_lock);
        esp_bt_hid_host_get_report(addr, ESP_HIDH_REPORT_TYPE_FEATURE, 0x02, 37);
    }
    if (bits & EV_LIGHTBAR) {
        send_output();
    }
    if (bits & (EV_RADIO | EV_LINK_UP | EV_PAIR | EV_MODE)) {
        if (powered && (bits & EV_RADIO)) {
            bonds_refresh();
        }
        apply_radio();
    }
}

static void gamepad_task(void *arg) {
    (void)arg;
    idle_since_us = esp_timer_get_time();
    if (mode_on) {
        mode_power_on();
    }
    for (;;) {
        uint32_t bits = 0;
        xTaskNotifyWait(0, UINT32_MAX, &bits, pdMS_TO_TICKS(WATCHDOG_MS));
        if (bits) {
            handle_events(bits);
        }
        watchdog_fire();
    }
}

void openmbot_gamepad_start(void) {
    if (started) {
        return;
    }
    started = true;
    esp_err_t nvs = nvs_flash_init();  // Bluedroid keeps its link keys here; MicroPython opens it later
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
    xTaskCreatePinnedToCore(gamepad_task, "core_gamepad", GP_TASK_STACK, NULL, GP_TASK_PRIORITY, &task,
                            GP_TASK_CORE);
}

void openmbot_gamepad_pair(bool on) {
    if (!started) {
        return;
    }
    pair_request = on;
    notify(EV_PAIR);
}

void openmbot_gamepad_mode_set(bool on) {
    if (!started) {
        return;
    }
    mode_request = on;
    notify(EV_MODE);
}

bool openmbot_gamepad_radio_busy(void) {
    return mode_on && powered;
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
