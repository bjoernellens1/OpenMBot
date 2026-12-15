/* SPDX-License-Identifier: MIT */
// Persistence of the control parameters (control_params.h) in the "openmbot" NVS namespace, one blob.
// Load runs once at boot (openmbot_motion_start); save only on request while nothing drives, because the
// flash write stalls the caches for a few milliseconds (same rule as the audio pin setting).

#include <string.h>

#include "nvs.h"

#include "control_params.h"

#define NAMESPACE "openmbot"
#define KEY "ctlprm"

typedef struct {
    uint32_t layout;  // sizeof(ctl_params_t): a layout change invalidates a stored blob
    ctl_params_t params;
} stored_t;

bool openmbot_control_params_load(void) {
    nvs_handle_t handle;
    if (nvs_open(NAMESPACE, NVS_READONLY, &handle) != ESP_OK) {
        return false;
    }
    stored_t stored;
    size_t length = sizeof(stored);
    const bool ok = nvs_get_blob(handle, KEY, &stored, &length) == ESP_OK && length == sizeof(stored)
        && stored.layout == sizeof(ctl_params_t) && ctl_params_sane(&stored.params);
    nvs_close(handle);
    if (!ok) {
        return false;
    }
    ctl_params_t *target = (ctl_params_t *)openmbot_control_params();
    *target = stored.params;
    return true;
}

bool openmbot_control_params_save(void) {
    nvs_handle_t handle;
    if (nvs_open(NAMESPACE, NVS_READWRITE, &handle) != ESP_OK) {
        return false;
    }
    stored_t stored = {.layout = sizeof(ctl_params_t), .params = *openmbot_control_params()};
    bool ok = nvs_set_blob(handle, KEY, &stored, sizeof(stored)) == ESP_OK && nvs_commit(handle) == ESP_OK;
    nvs_close(handle);
    return ok;
}
