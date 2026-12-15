/* SPDX-License-Identifier: MIT */
// See handling.h and docs/HANDLING.md. The detector state is owned by the estimator task; other tasks read a
// published copy.

#include <math.h>
#include <string.h>

#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "py/runtime.h"

#include "events.h"
#include "handling.h"
#include "motion.h"

#if __has_include("stuck.h")  // feat/stuck-detect merged: its LIFTED verdict (wheels spin in the air) is an input
#include "stuck.h"
#define HANDLING_HAVE_STUCK 1
#endif

#define STALE_US 500000
#define ACTIVITY_US 2000000
#define RAD_TO_DEG 57.29577951308232f
#define GESTURE_RING 8

typedef struct {
    uint32_t seq, ms;
    uint8_t kind;  // 1 tilt_wake, 2 shake, 3 tap2
} gesture_t;

static portMUX_TYPE lock = portMUX_INITIALIZER_UNLOCKED;
static handling_t detector;            // estimator task only
static bool initialised;
static float held_pose[4];             // x y z yaw at the pick-up
static openmbot_handling_t published;
static openmbot_relocalize_t relocalize;
static bool cfg_gestures;              // opt-in
static bool cfg_reaction = true;
static volatile bool frozen;
static volatile bool clear_request;     // handling_relocalized(): applied by the estimator task
static gesture_t gestures[GESTURE_RING];
static uint32_t gesture_seq;
static int64_t wake_until_us, activity_us;
static const char *const gesture_names[] = {"", "tilt_wake", "shake", "tap2"};

static void gesture_post(uint8_t kind, int64_t now_us) {
    portENTER_CRITICAL(&lock);
    gestures[gesture_seq % GESTURE_RING] = (gesture_t){.seq = gesture_seq + 1, .ms = (uint32_t)(now_us / 1000), .kind = kind};
    ++gesture_seq;
    portEXIT_CRITICAL(&lock);
}

static bool wheels_free(void) {
    #ifdef HANDLING_HAVE_STUCK
    return openmbot_stuck_read().state == STUCK_LIFTED;
    #else
    return false;
    #endif
}

void openmbot_handling_window(const attitude_in_t *in, const attitude_t *att, const openmbot_estimation_t *wheel,
    bool encoders_current, const openmbot_fusion_t *fusion, const attitude_pose_t *pose6, int64_t now_us) {
    if (!initialised) {
        handling_reset(&detector);
        initialised = true;
    }
    #if OPENMBOT_MOTION
    const openmbot_motion_status_t motion = openmbot_motion_status();
    #else
    const openmbot_motion_status_t motion = {0};
    #endif
    if (clear_request) {
        clear_request = false;
        handling_relocalized(&detector);
    }
    bool gestures_on;
    portENTER_CRITICAL(&lock);
    gestures_on = cfg_gestures;
    portEXIT_CRITICAL(&lock);
    const handling_in_t hin = {
        .dt_s = in->dt_s, .accel_ok = true, .ax_g = in->ax_g, .ay_g = in->ay_g, .az_g = in->az_g,
        .gyro_ok = true, .gx_rps = in->gx_rps, .gy_rps = in->gy_rps, .gz_rps = in->gz_rps,
        .up_ok = att->valid, .ux = att->gx, .uy = att->gy, .uz = att->gz,
        .wheel_ok = encoders_current && wheel->valid && wheel->rate_valid,
        .wheel_v_mps = wheel->v_mps, .wheel_w_rps = wheel->w_rps,
        .driving = motion.driving, .armed = motion.owner != 0, .wheels_free = wheels_free(),
        .gestures = gestures_on,
    };
    const handling_state_t before = detector.state;
    const uint32_t events = handling_step(&detector, &hin);
    const float pose[4] = {fusion->fx_m + pose6->corr_x_m, fusion->fy_m + pose6->corr_y_m, pose6->z_m, fusion->fyaw_rad};
    frozen = handling_hold(&detector);
    if (events & HANDLING_EV_PICKED_UP) {
        memcpy(held_pose, pose, sizeof(held_pose));  // the fusion has been integrating nothing for ~0.5 s: this is the pose
    }
    portENTER_CRITICAL(&lock);
    if (detector.state != before || published.updated_us == 0) {
        published.since_us = now_us;
    }
    published.state = detector.state;
    published.pose_unreliable = detector.pose_unreliable;
    published.on_stand = detector.on_stand;
    published.gestures = gestures_on;
    published.reaction = cfg_reaction;
    published.score = detector.score;
    published.sigma_xy_m = detector.sigma_xy_m;
    published.sigma_yaw_rad = detector.sigma_yaw_rad;
    published.tilt_rad = detector.tilt_rad;
    published.picks = detector.picks;
    published.put_downs = detector.put_downs;
    published.tilt_wakes = detector.tilt_wakes;
    published.shakes = detector.shakes;
    published.taps = detector.taps;
    published.updated_us = now_us;
    if (events & HANDLING_EV_PUT_DOWN) {
        relocalize = (openmbot_relocalize_t){
            .seq = ++published.relocalize_seq, .time_us = now_us,
            .x_m = held_pose[0], .y_m = held_pose[1], .z_m = held_pose[2], .yaw_rad = held_pose[3],
            .sigma_xy_m = detector.sigma_xy_m, .sigma_yaw_rad = detector.sigma_yaw_rad,
            .handled_s = detector.handled_s, .ref_change_rad = detector.ref_change_rad,
        };
    }
    if (events & (HANDLING_EV_PICKED_UP | HANDLING_EV_PUT_DOWN | HANDLING_EV_TILT_WAKE)) {
        activity_us = now_us;
    }
    if (events & HANDLING_EV_TILT_WAKE) {
        wake_until_us = now_us + ACTIVITY_US;
    }
    portEXIT_CRITICAL(&lock);
    if (events == 0) {
        return;
    }
    // At most a handful of events per handling (the detector has hysteresis), 50 characters each.
    if (events & HANDLING_EV_PICKED_UP) {
        openmbot_event_post(EV_SEV_INFO, "handling: picked up, odometry held");
    }
    if (events & HANDLING_EV_CARRIED) {
        openmbot_event_post(EV_SEV_INFO, "handling: carried");
    }
    if (events & HANDLING_EV_PUT_DOWN) {
        openmbot_event_postf(EV_SEV_INFO, "relocalize: +-%.1f m +-%.0f deg after %.0f s", (double)detector.sigma_xy_m,
            (double)(detector.sigma_yaw_rad * RAD_TO_DEG), (double)detector.handled_s);
    }
    if (events & HANDLING_EV_SETTLED) {
        openmbot_event_post(EV_SEV_INFO, "handling: put down, odometry resumed");
    }
    if (events & HANDLING_EV_TILT_WAKE) {
        gesture_post(1, now_us);
        openmbot_event_post(EV_SEV_INFO, "gesture: tilt to wake");
    }
    if (events & HANDLING_EV_SHAKE) {
        gesture_post(2, now_us);
        openmbot_event_post(EV_SEV_INFO, "gesture: shake");
    }
    if (events & HANDLING_EV_TAP2) {
        gesture_post(3, now_us);
        openmbot_event_post(EV_SEV_INFO, "gesture: double tap");
    }
}

bool openmbot_handling_frozen(void) {
    return frozen;
}

openmbot_handling_t openmbot_handling_read(void) {
    portENTER_CRITICAL(&lock);
    openmbot_handling_t copy = published;
    copy.gestures = cfg_gestures;
    copy.reaction = cfg_reaction;
    portEXIT_CRITICAL(&lock);
    if (copy.updated_us == 0 || esp_timer_get_time() - copy.updated_us > STALE_US) {
        copy.state = HANDLING_ON_GROUND;  // no fresh IMU window: nothing is claimed
    }
    return copy;
}

openmbot_relocalize_t openmbot_handling_relocalize_read(void) {
    portENTER_CRITICAL(&lock);
    const openmbot_relocalize_t copy = relocalize;
    portEXIT_CRITICAL(&lock);
    return copy;
}

bool openmbot_handling_reaction(void) {
    const openmbot_handling_t s = openmbot_handling_read();
    return s.reaction && s.state != HANDLING_ON_GROUND;
}

bool openmbot_handling_activity(int64_t now_us) {
    portENTER_CRITICAL(&lock);
    const bool active = (published.state != HANDLING_ON_GROUND && now_us - published.updated_us < STALE_US)
        || (activity_us != 0 && now_us - activity_us < ACTIVITY_US) || now_us < wake_until_us;
    portEXIT_CRITICAL(&lock);
    return active;
}

// handling_config([gestures[, reaction]]) -> (gestures, reaction). gestures (tilt-to-wake, shake, double tap) are
// opt-in and default off; reaction (held odometry is always on) False reports only: no drive stop.
static mp_obj_t handling_config(size_t n_args, const mp_obj_t *args) {
    portENTER_CRITICAL(&lock);
    if (n_args > 0 && args[0] != mp_const_none) {
        cfg_gestures = mp_obj_is_true(args[0]);
    }
    if (n_args > 1 && args[1] != mp_const_none) {
        cfg_reaction = mp_obj_is_true(args[1]);
    }
    mp_obj_t items[] = {mp_obj_new_bool(cfg_gestures), mp_obj_new_bool(cfg_reaction)};
    portEXIT_CRITICAL(&lock);
    return mp_obj_new_tuple(2, items);
}
MP_DEFINE_CONST_FUN_OBJ_VAR_BETWEEN(openmbot_handling_config_obj, 0, 2, handling_config);

static void put(mp_obj_t dict, const char *key, mp_obj_t value) {
    mp_obj_dict_store(dict, mp_obj_new_str(key, strlen(key)), value);
}

// handling_relocalize() -> None before the first put-down, else a dict for the SLAM: seq (counts put-downs), time_us,
// x y z yaw (last known pose, local frame, z up), sigma_xy / sigma_yaw (1 sigma), handled_s, ref_change (rad).
static mp_obj_t handling_relocalize_fn(void) {
    const openmbot_relocalize_t r = openmbot_handling_relocalize_read();
    if (r.seq == 0) {
        return mp_const_none;
    }
    mp_obj_t d = mp_obj_new_dict(0);
    put(d, "seq", mp_obj_new_int_from_uint(r.seq));
    put(d, "time_us", mp_obj_new_int_from_ull((uint64_t)r.time_us));
    put(d, "x", mp_obj_new_float(r.x_m));
    put(d, "y", mp_obj_new_float(r.y_m));
    put(d, "z", mp_obj_new_float(r.z_m));
    put(d, "yaw", mp_obj_new_float(r.yaw_rad));
    put(d, "sigma_xy", mp_obj_new_float(r.sigma_xy_m));
    put(d, "sigma_yaw", mp_obj_new_float(r.sigma_yaw_rad));
    put(d, "handled_s", mp_obj_new_float(r.handled_s));
    put(d, "ref_change", mp_obj_new_float(r.ref_change_rad));
    return d;
}
MP_DEFINE_CONST_FUN_OBJ_0(openmbot_handling_relocalize_obj, handling_relocalize_fn);

// handling_relocalized(): the SLAM has relocalized, the pose is reliable again (clears pose_unreliable).
static mp_obj_t handling_relocalized_fn(void) {
    clear_request = true;
    return mp_const_none;
}
MP_DEFINE_CONST_FUN_OBJ_0(openmbot_handling_relocalized_obj, handling_relocalized_fn);

// gesture_events([since_seq]) -> (latest_seq, [(seq, name, ms), ...]) of the gestures newer than since_seq (at most
// the last 8). name is "tilt_wake", "shake" or "tap2"; poll with the returned latest_seq.
static mp_obj_t gesture_events(size_t n_args, const mp_obj_t *args) {
    const uint32_t since = n_args > 0 ? (uint32_t)mp_obj_get_int(args[0]) : 0;
    mp_obj_t list = mp_obj_new_list(0, NULL);
    portENTER_CRITICAL(&lock);
    const uint32_t latest = gesture_seq;
    gesture_t copy[GESTURE_RING];
    memcpy(copy, gestures, sizeof(copy));
    portEXIT_CRITICAL(&lock);
    const uint32_t first = latest > GESTURE_RING ? latest - GESTURE_RING : 0;
    for (uint32_t seq = first; seq < latest; ++seq) {
        const gesture_t g = copy[seq % GESTURE_RING];
        if (g.seq > since) {
            mp_obj_t item[] = {mp_obj_new_int_from_uint(g.seq), mp_obj_new_str(gesture_names[g.kind], strlen(gesture_names[g.kind])),
                mp_obj_new_int_from_uint(g.ms)};
            mp_obj_list_append(list, mp_obj_new_tuple(3, item));
        }
    }
    mp_obj_t result[] = {mp_obj_new_int_from_uint(latest), list};
    return mp_obj_new_tuple(2, result);
}
MP_DEFINE_CONST_FUN_OBJ_VAR_BETWEEN(openmbot_gesture_events_obj, 0, 1, gesture_events);

mp_obj_t openmbot_handling_health(void) {
    const openmbot_handling_t s = openmbot_handling_read();
    mp_obj_t row = mp_obj_new_dict(0);
    const char *name = handling_state_name(s.state);
    put(row, "state", mp_obj_new_str(name, strlen(name)));
    put(row, "unreliable", mp_obj_new_bool(s.pose_unreliable));
    put(row, "on_stand", mp_obj_new_bool(s.on_stand));
    put(row, "score", mp_obj_new_float(s.score));
    put(row, "tilt_deg", mp_obj_new_float(s.tilt_rad * RAD_TO_DEG));
    put(row, "sigma_xy", mp_obj_new_float(s.sigma_xy_m));
    put(row, "sigma_yaw", mp_obj_new_float(s.sigma_yaw_rad));
    put(row, "picks", mp_obj_new_int_from_uint(s.picks));
    put(row, "put_downs", mp_obj_new_int_from_uint(s.put_downs));
    put(row, "relocalize_seq", mp_obj_new_int_from_uint(s.relocalize_seq));
    put(row, "tilt_wakes", mp_obj_new_int_from_uint(s.tilt_wakes));
    put(row, "shakes", mp_obj_new_int_from_uint(s.shakes));
    put(row, "taps", mp_obj_new_int_from_uint(s.taps));
    put(row, "gestures", mp_obj_new_bool(s.gestures));
    put(row, "reaction", mp_obj_new_bool(s.reaction));
    return row;
}
