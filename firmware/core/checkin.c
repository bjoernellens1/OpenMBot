/* SPDX-License-Identifier: MIT */
// RTC-memory store for the last known ground station (docs/CHECKIN.md).

#include "checkin.h"

#include "esp_attr.h"

#define CHECKIN_MAGIC 0x4B434843u  // "CHCK"

typedef struct {
    uint32_t magic;
    uint32_t addr_be;
    uint32_t port;
    uint32_t check;  // magic ^ addr ^ port: rejects garbage after a power-on (RTC_NOINIT is undefined)
} checkin_peer_t;

static RTC_NOINIT_ATTR checkin_peer_t stored;

static uint32_t check_of(const checkin_peer_t *p) {
    return p->magic ^ p->addr_be ^ p->port;
}

void openmbot_checkin_remember(uint32_t addr_be, uint16_t port) {
    if (addr_be == 0 || port == 0) {
        return;
    }
    if (stored.magic == CHECKIN_MAGIC && stored.check == check_of(&stored)
            && stored.addr_be == addr_be && stored.port == port) {
        return;
    }
    stored.magic = CHECKIN_MAGIC;
    stored.addr_be = addr_be;
    stored.port = port;
    stored.check = check_of(&stored);
}

bool openmbot_checkin_recall(uint32_t *addr_be, uint16_t *port) {
    if (stored.magic != CHECKIN_MAGIC || stored.check != check_of(&stored)
            || stored.addr_be == 0 || stored.port == 0 || stored.port > 0xFFFF) {
        return false;
    }
    *addr_be = stored.addr_be;
    *port = (uint16_t)stored.port;
    return true;
}
