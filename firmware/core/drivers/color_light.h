/* SPDX-License-Identifier: MIT */
#pragma once

#include <math.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* Brightness of the quad colour sensor's LEDs (pure logic, header only; tests/test_color_light.py compiles it on
 * the host). PROVISIONAL: the module's set_rgb_color (command 17) is registered with one BYTE parameter and only
 * preset modes were tried (docs/DRIVERS.md); which values dim or switch the light off is verified on hardware with
 * `scripts/peripheral_probe.py step color_brightness:sweep`. The model here is a colour triple (r, g, b, 0..255
 * each, default white) scaled by a gamma-aware brightness and sent as three 7-bit BYTEs.
 *
 * Auto mode (default): the effective brightness is the user's brightness capped by what the robot is doing:
 *   - colour sensor off (peripheral power, STANDBY/DEEP): 0
 *   - nobody read color_sensor() for COLOR_LIGHT_IDLE_OFF_US (POST, line following and apps read it): 0
 *   - power level IDLE: at most COLOR_LIGHT_IDLE_PCT
 *   - otherwise the user's brightness (default 100).
 * 0 % sends the `off_value` triple (0,0,0 unless the probe found that the module needs a minimum). */
enum {
    COLOR_LIGHT_IDLE_OFF_US = 10000000,
    COLOR_LIGHT_IDLE_PCT = 30,
    COLOR_LIGHT_FRAME_MAX = 16,
};

typedef struct {
    uint8_t user_pct;       // requested brightness 0..100 (default 100)
    bool autom;             // apply the caps above (default true)
    uint8_t r, g, b;        // colour at full brightness, 0..255 (default white)
    uint8_t off_value;      // per-channel value sent at 0 % (7-bit, default 0)
    int64_t consumer_us;    // last color_sensor() read (or boot)
    uint8_t applied_pct;    // what the module was last told (100 = its power-on state)
    bool dirty;             // the triple or the off value changed: send again even at the same percentage
} color_light_t;

static inline void color_light_init(color_light_t *c, int64_t now_us) {
    *c = (color_light_t){.user_pct = 100, .autom = true, .r = 255, .g = 255, .b = 255, .consumer_us = now_us,
                         .applied_pct = 100};
}

static inline uint8_t color_light_clamp_pct(int pct) {
    return (uint8_t)(pct < 0 ? 0 : pct > 100 ? 100 : pct);
}

// Perceptual scaling: output = value * (pct / 100) ^ 2.2, so 50 % looks about half as bright.
static inline uint8_t color_light_gamma(uint8_t value, unsigned pct) {
    if (pct >= 100) {
        return value;
    }
    if (pct == 0) {
        return 0;
    }
    return (uint8_t)lroundf((float)value * powf((float)pct / 100.0f, 2.2f));
}

static inline void color_light_note_consumer(color_light_t *c, int64_t now_us) {
    c->consumer_us = now_us;
}

static inline uint8_t color_light_effective_pct(const color_light_t *c, bool sensor_on, bool level_idle,
                                                bool level_standby, int64_t now_us) {
    if (!c->autom) {
        return c->user_pct;
    }
    if (!sensor_on || level_standby || now_us - c->consumer_us >= COLOR_LIGHT_IDLE_OFF_US) {
        return 0;
    }
    return level_idle && c->user_pct > COLOR_LIGHT_IDLE_PCT ? COLOR_LIGHT_IDLE_PCT : c->user_pct;
}

// True when `pct` must be sent now (changed since the last send, or the colour changed).
static inline bool color_light_needs_send(const color_light_t *c, uint8_t pct) {
    return c->dirty || pct != c->applied_pct;
}

// The three 7-bit channel values for a brightness (0 % = off_value).
static inline void color_light_values(const color_light_t *c, uint8_t pct, uint8_t out[3]) {
    if (pct == 0) {
        out[0] = out[1] = out[2] = c->off_value & 0x7f;
        return;
    }
    out[0] = (uint8_t)(color_light_gamma(c->r, pct) >> 1);
    out[1] = (uint8_t)(color_light_gamma(c->g, pct) >> 1);
    out[2] = (uint8_t)(color_light_gamma(c->b, pct) >> 1);
}

static inline void color_light_mark_sent(color_light_t *c, uint8_t pct) {
    c->applied_pct = pct;
    c->dirty = false;
}
