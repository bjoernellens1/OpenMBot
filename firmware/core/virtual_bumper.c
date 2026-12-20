/* SPDX-License-Identifier: MIT */
/* PSRAM-backed ESP-IDF Virtual Bumper service wrapping H0.4 C99 FP32 kernel.
 *
 * Compiled only when OPENMBOT_IMPACT_H0=1 (opt-in Option A).
 * Zero large static arrays in internal DRAM: virtual_bumper_state_t is allocated
 * once at boot in PSRAM via heap_caps_calloc(MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT),
 * and zero allocations occur in tick paths.
 *
 * Strictly advisory sensing — never writes to motion.c or motor outputs.
 */

#include <stddef.h>
#include <string.h>

#include "esp_heap_caps.h"
#include "freertos/FreeRTOS.h"
#include "py/obj.h"
#include "py/runtime.h"

#include "events.h"
#include "impact_h0_weights_default.h"
#include "virtual_bumper.h"

typedef struct {
    uint32_t seq;
    uint32_t samples;
    uint32_t triggers;
    uint32_t events;
    uint32_t static_hits;
    uint32_t external_hits;
    uint32_t ignored;
    bool has_last;
    virtual_bumper_event_t last;
} vb_published_t;

static portMUX_TYPE vb_lock = portMUX_INITIALIZER_UNLOCKED;
static virtual_bumper_state_t *vb_state;
static vb_published_t vb_pub;
static bool vb_available;

void openmbot_virtual_bumper_start(void) {
    if (vb_state != NULL) {
        return;
    }
    virtual_bumper_state_t *st = heap_caps_calloc(
        1, sizeof(virtual_bumper_state_t), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT
    );
    if (st == NULL) {
        portENTER_CRITICAL(&vb_lock);
        vb_available = false;
        portEXIT_CRITICAL(&vb_lock);
        return;
    }
    virtual_bumper_init(st, &IMPACT_H04_DEFAULT_MODEL);
    portENTER_CRITICAL(&vb_lock);
    vb_state = st;
    memset(&vb_pub, 0, sizeof(vb_pub));
    vb_available = true;
    portEXIT_CRITICAL(&vb_lock);
}

bool openmbot_virtual_bumper_step(uint64_t time_us, const impact_h0_sample_t *sample,
                                  virtual_bumper_event_t *out_event) {
    if (!vb_available || vb_state == NULL || sample == NULL) {
        return false;
    }

    virtual_bumper_event_t ev;
    bool fired = virtual_bumper_step(vb_state, time_us, sample, &ev);
    if (fired && out_event != NULL) {
        *out_event = ev;
    }

    portENTER_CRITICAL(&vb_lock);
    vb_pub.seq = vb_state->seq;
    vb_pub.samples = vb_state->samples;
    vb_pub.triggers = vb_state->triggers;
    vb_pub.events = vb_state->events;
    vb_pub.static_hits = vb_state->static_hits;
    vb_pub.external_hits = vb_state->external_hits;
    vb_pub.ignored = vb_state->ignored;
    if (fired) {
        vb_pub.has_last = true;
        vb_pub.last = ev;
    }
    portEXIT_CRITICAL(&vb_lock);

    if (fired) {
        openmbot_event_postf(
            EV_SEV_INFO,
            "vbumper z=%u h=%u act=%u hyp=%u c=%u",
            (unsigned)ev.bumper_zone,
            (unsigned)ev.height_band,
            (unsigned)ev.slam_action,
            (unsigned)ev.top_hypothesis,
            (unsigned)(ev.confidence * 100.0f)
        );
    }
    return fired;
}

/* native_core.virtual_bumper() -> dict */
static mp_obj_t read_virtual_bumper(void) {
    vb_published_t snap;
    bool avail;
    portENTER_CRITICAL(&vb_lock);
    snap = vb_pub;
    avail = vb_available;
    portEXIT_CRITICAL(&vb_lock);

    impact_h0_footprint_t fp;
    memset(&fp, 0, sizeof(fp));
    (void)impact_h04_get_footprint(&IMPACT_H04_DEFAULT_MODEL, &fp);

    mp_obj_t last_obj = mp_const_none;
    if (snap.has_last) {
        mp_obj_t last = mp_obj_new_dict(10);
        #define LAST(k, v) mp_obj_dict_store(last, MP_OBJ_NEW_QSTR(k), (v))
        LAST(MP_QSTR_time_us, mp_obj_new_int_from_ull(snap.last.time_us));
        LAST(MP_QSTR_seq, mp_obj_new_int_from_uint(snap.last.seq));
        LAST(MP_QSTR_bumper_zone, MP_OBJ_NEW_SMALL_INT(snap.last.bumper_zone));
        LAST(MP_QSTR_height_band, MP_OBJ_NEW_SMALL_INT(snap.last.height_band));
        LAST(MP_QSTR_slam_action, MP_OBJ_NEW_SMALL_INT(snap.last.slam_action));
        LAST(MP_QSTR_top_hypothesis, MP_OBJ_NEW_SMALL_INT(snap.last.top_hypothesis));
        LAST(MP_QSTR_confidence, mp_obj_new_float(snap.last.confidence));
        mp_obj_t xyz[] = {
            mp_obj_new_float(snap.last.contact_xyz_m[0]),
            mp_obj_new_float(snap.last.contact_xyz_m[1]),
            mp_obj_new_float(snap.last.contact_xyz_m[2]),
        };
        LAST(MP_QSTR_contact_xyz_m, mp_obj_new_tuple(3, xyz));
        mp_obj_t nxy[] = {
            mp_obj_new_float(snap.last.contact_normal_xy[0]),
            mp_obj_new_float(snap.last.contact_normal_xy[1]),
        };
        LAST(MP_QSTR_contact_normal_xy, mp_obj_new_tuple(2, nxy));
        mp_obj_t imp[] = {
            mp_obj_new_float(snap.last.impulse_6d[0]),
            mp_obj_new_float(snap.last.impulse_6d[1]),
            mp_obj_new_float(snap.last.impulse_6d[2]),
            mp_obj_new_float(snap.last.impulse_6d[3]),
            mp_obj_new_float(snap.last.impulse_6d[4]),
            mp_obj_new_float(snap.last.impulse_6d[5]),
        };
        LAST(MP_QSTR_impulse_6d, mp_obj_new_tuple(6, imp));
        #undef LAST
        last_obj = last;
    }

    mp_obj_t fp_dict = mp_obj_new_dict(3);
    mp_obj_dict_store(fp_dict, MP_OBJ_NEW_QSTR(MP_QSTR_rodata_bytes),
                      mp_obj_new_int_from_uint((mp_uint_t)fp.total_const_rodata_bytes));
    mp_obj_dict_store(fp_dict, MP_OBJ_NEW_QSTR(MP_QSTR_state_ram_bytes),
                      mp_obj_new_int_from_uint((mp_uint_t)sizeof(virtual_bumper_state_t)));
    mp_obj_dict_store(fp_dict, MP_OBJ_NEW_QSTR(MP_QSTR_psram_backed),
                      mp_obj_new_bool(avail));

    mp_obj_t dict = mp_obj_new_dict(10);
    #define STORE(k, v) mp_obj_dict_store(dict, MP_OBJ_NEW_QSTR(k), (v))
    STORE(MP_QSTR_available, mp_obj_new_bool(avail));
    STORE(MP_QSTR_seq, mp_obj_new_int_from_uint(snap.seq));
    STORE(MP_QSTR_samples, mp_obj_new_int_from_uint(snap.samples));
    STORE(MP_QSTR_triggers, mp_obj_new_int_from_uint(snap.triggers));
    STORE(MP_QSTR_events, mp_obj_new_int_from_uint(snap.events));
    STORE(MP_QSTR_static_hits, mp_obj_new_int_from_uint(snap.static_hits));
    STORE(MP_QSTR_external_hits, mp_obj_new_int_from_uint(snap.external_hits));
    STORE(MP_QSTR_ignored, mp_obj_new_int_from_uint(snap.ignored));
    STORE(MP_QSTR_last, last_obj);
    STORE(MP_QSTR_footprint, fp_dict);
    #undef STORE
    return dict;
}
MP_DEFINE_CONST_FUN_OBJ_0(openmbot_virtual_bumper_obj, read_virtual_bumper);
