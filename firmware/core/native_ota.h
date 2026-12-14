/* SPDX-License-Identifier: MIT */

#pragma once

#include <stdbool.h>
#include <stdint.h>

#define OPENMBOT_OTA_LABEL_MAX 16

// Takes ownership of an authenticated, nonblocking socket (session key from the Link TCP
// handshake) and replaces any earlier OTA session. Returns false and closes fd on failure.
bool openmbot_ota_open(int fd, const uint8_t session_key[32]);
// Socket of the OTA session, or -1.
int openmbot_ota_fd(void);
// Called every loop pass of the Link TCP task: reads when `readable`, enforces timeouts, reboots.
void openmbot_ota_service(bool readable);
// Running partition label (NUL terminated) and whether the image still awaits confirmation.
void openmbot_ota_state(char label[OPENMBOT_OTA_LABEL_MAX + 1], bool *pending_verify);
