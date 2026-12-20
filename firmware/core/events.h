/* SPDX-License-Identifier: MIT */
// Robot event ring and internal-RAM health metric (docs/STATUS.md "Visibility", docs/MEMORY.md).
//   openmbot_event_post()      any task or MicroPython: errors, warnings and boot/POST stages (also native_core.event())
//   openmbot_event_*           readers: the MAVLink task (STATUSTEXT) and native_core.errors() / health()['errors']
//   openmbot_mem_snapshot()    internal DRAM free / largest free block / minimum free, PSRAM free
#pragma once

#include <stdint.h>

#include "event_ring.h"

void openmbot_event_post(uint8_t severity, const char *text);
void openmbot_event_postf(uint8_t severity, const char *format, ...) __attribute__((format(printf, 2, 3)));
uint32_t openmbot_event_posted(void);
uint32_t openmbot_event_oldest(void);
int openmbot_event_get(uint32_t seq, ev_entry_t *out);
unsigned openmbot_event_problems(ev_entry_t *out, unsigned max);

typedef struct {
    uint32_t internal_free, internal_largest, internal_min, psram_free, psram_largest;
} openmbot_mem_t;
openmbot_mem_t openmbot_mem_snapshot(void);
