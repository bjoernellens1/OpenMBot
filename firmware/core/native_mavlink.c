/* SPDX-License-Identifier: MIT */
// MAVLink 2 stage M1: heartbeat and read-only telemetry over UDP, see docs/MAVLINK.md.
// All framing comes from the upstream generated library in third_party/mavlink.

#include <errno.h>
#include <fcntl.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "esp_heap_caps.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/idf_additions.h"
#include "freertos/task.h"
#include "lwip/inet.h"
#include "lwip/sockets.h"

#define MAVLINK_COMM_NUM_BUFFERS 1
// Upstream generated headers take addresses of packed members (harmless on Xtensa, byte-wise copies).
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Waddress-of-packed-member"
#include "third_party/mavlink/common/mavlink.h"
#include "attitude_logic.h"
#pragma GCC diagnostic pop

#include "mavlink/mavlink_msg_openmbot_hw.h"
#include "mavlink/mavlink_msg_openmbot_post.h"
#include "mavlink/mavlink_msg_openmbot_power.h"
#include "mavlink/mavlink_msg_openmbot_presentation.h"  // private dialect, mavlink/openmbot.xml
#include "mavlink/mavlink_msg_openmbot_state.h"
#if OPENMBOT_CONTACT
#include "mavlink/mavlink_msg_openmbot_contact_event.h"
#include "contact_feed.h"
#endif
#if OPENMBOT_SLAM
#include "mavlink/mavlink_msg_openmbot_slam_state.h"
#include "mavlink/mavlink_msg_openmbot_slam_wall.h"
#include "slam.h"
#include "slam_svc.h"
#endif

#include "core_state.h"
#include "debug_gates.h"
#include "motion.h"
#include "presentation.h"
#include "quad_color.h"
#if OPENMBOT_BOARD_IO
#include "board_io.h"
#endif
#if OPENMBOT_ESTIMATION
#include "estimation.h"
#if OPENMBOT_IMU
#include "imu.h"
#endif
#endif
#if OPENMBOT_GAMEPAD
#include "gamepad.h"
#endif
#if OPENMBOT_AUDIO
#include "audio.h"
#endif
#if OPENMBOT_HW
#include "hw_command.h"
#include "events.h"
#include "hw_reset.h"
#include "peripherals.h"
#include "selftest.h"
#include "power_state.h"
#include "shield_supervisor.h"
#endif
#include "native_mavlink.h"
#include "checkin.h"
#include "esp_netif.h"
#if OPENMBOT_POWER
#include "power.h"
#else
// Builds without the power manager: no deep sleep, so no check-in; the stay-awake command is acknowledged only.
static bool openmbot_power_checkin_pending(void) { return false; }
static void openmbot_power_checkin_done(void) {}
static void openmbot_power_keep_awake(uint32_t seconds) { (void)seconds; }
static uint32_t openmbot_power_deep_sleep_count(void) { return 0; }
#endif
#include "native_mavlink_cmd.h"

enum {
    MAV_CORE = 1,
    MAV_PRIORITY = 3,
    STACK_BYTES = 6144,  // M3: signature check and command handling run on this stack
    SYSTEM_ID = 1,
    TICK_MS = 10,
};

#define WHEEL_RADIUS_M 0.0325
#define BATTERY_EMPTY_MV 3300
#define BATTERY_FULL_MV 4200
#define SONAR_MIN_CM 3
#define SONAR_MAX_CM 300

static StaticTask_t mav_task;
static volatile TaskHandle_t mav_handle;
static bool started;
static uint16_t udp_port;
// Single writer (the task); readers take unlocked word-sized snapshots for health display.
static volatile uint32_t tx_count;
static volatile uint32_t rx_count;
static volatile bool have_peer;
static int64_t last_peer_us;  // last valid packet from the ground station
#define PEER_TIMEOUT_US 5000000  // GCS heartbeats arrive at 1 Hz

static int sock = -1;
static struct sockaddr_in peer;
static uint8_t out_buffer[MAVLINK_MAX_PACKET_LEN];
static mavlink_message_t out_message;
static mavlink_message_t in_message;
static mavlink_status_t in_status;

static volatile bool bt_profile;  // reduced stream rates while Bluetooth is powered

openmbot_mavlink_health_t openmbot_mavlink_health(void) {
    openmbot_mavlink_health_t health = {
        .tx = tx_count,
        .rx = rx_count,
        .peer = have_peer,
        .bt_profile = bt_profile,
        .stack_free = mav_handle != NULL ? uxTaskGetStackHighWaterMark(mav_handle) : 0,
    };
    return health;
}

static bool send_message(void) {
    uint16_t length = mavlink_msg_to_send_buffer(out_buffer, &out_message);
    // Nonblocking: a full queue drops this sample, the next period replaces it.
    if (sendto(sock, out_buffer, length, 0, (struct sockaddr *)&peer, sizeof(peer)) == (ssize_t)length) {
        ++tx_count;
        return true;
    }
    return false;
}

// Datagram batching for the scheduled sensor streams only: packets packed in one scheduler tick
// append here and go out as a single <= BATCH_MAX_LEN byte unicast UDP datagram. ODOMETRY,
// heartbeat, ACK, TIMESYNC and the command watchdog keep using send_message()/send_prepared()
// directly, so they stay immediate. Single writer (the task); no waits, no allocation.
#define BATCH_MAX_LEN 1200
// MAVLINK_MAX_PACKET_LEN bytes of headroom past the cap: a non-fitting message is serialized
// during the probe first and can never write past the array.
static uint8_t batch_buffer[BATCH_MAX_LEN + MAVLINK_MAX_PACKET_LEN];
static uint16_t batch_len;
static uint16_t batch_count;

static void flush_batch(void) {
    if (batch_len == 0) {
        return;
    }
    // Nonblocking: a full queue drops the batch, the next tick replaces it. Health counts stay
    // per message, as with single-message sends.
    if (sendto(sock, batch_buffer, batch_len, 0, (struct sockaddr *)&peer, sizeof(peer)) == (ssize_t)batch_len) {
        tx_count += batch_count;
    }
    batch_len = 0;
    batch_count = 0;
}

static void batch_message(void) {
    uint16_t length = mavlink_msg_to_send_buffer(batch_buffer + batch_len, &out_message);
    if (batch_len + length > BATCH_MAX_LEN) {
        flush_batch();  // overflow flush: the batch that fits goes now, this message starts a new one
        length = mavlink_msg_to_send_buffer(batch_buffer, &out_message);
    }
    batch_len += length;
    ++batch_count;
}

static int battery_percent(int32_t mv) {
    if (mv <= BATTERY_EMPTY_MV) {
        return 0;
    }
    if (mv >= BATTERY_FULL_MV) {
        return 100;
    }
    return (mv - BATTERY_EMPTY_MV) * 100 / (BATTERY_FULL_MV - BATTERY_EMPTY_MV);
}

static void send_heartbeat(void) {
    openmbot_motion_status_t motion = openmbot_motion_status();
    bool armed = motion.owner != 0;
    uint8_t base = MAV_MODE_FLAG_CUSTOM_MODE_ENABLED | (armed ? MAV_MODE_FLAG_SAFETY_ARMED : 0);
    mavlink_msg_heartbeat_pack(SYSTEM_ID, MAV_COMP_ID_AUTOPILOT1, &out_message,
        MAV_TYPE_GROUND_ROVER, MAV_AUTOPILOT_GENERIC, base, (uint32_t)motion.owner,
        armed ? MAV_STATE_ACTIVE : MAV_STATE_STANDBY);
    send_message();
}

// Gyro health for SYS_STATUS / SCALED_IMU / ATTITUDE: the driver sees plausible data (not off, stuck
// or saturated) and the estimator is not holding yaw while it re-measures the bias.
static bool gyro_healthy(void) {
    #if OPENMBOT_ESTIMATION && OPENMBOT_IMU
    return openmbot_imu_read().gyro_valid && !openmbot_fusion_read().hold;
    #else
    return false;
    #endif
}

static void send_battery(int64_t now_us, bool sys_status, bool battery_status) {
    core_sample_t battery;
    openmbot_core_snapshot(MBUILD_BATTERY, 1, &battery);
    // openmbot_core_sample_current is the chassis-aware, plausibility-checked freshness rule.
    bool fresh = openmbot_core_sample_current(MBUILD_BATTERY, &battery, now_us)
        && battery.result == MBUILD_SAMPLE;
    int32_t mv = fresh ? battery.wire_value : 0;
    uint32_t sensors = fresh ? MAV_SYS_STATUS_SENSOR_BATTERY : 0;
    uint32_t present = MAV_SYS_STATUS_SENSOR_BATTERY, health = sensors;
    uint8_t charge_state = fresh ? MAV_BATTERY_CHARGE_STATE_OK : MAV_BATTERY_CHARGE_STATE_UNDEFINED;
    #if OPENMBOT_HW
    {
        // Power-state model: charge state, and the sensors that exist only while the chassis is powered.
        const openmbot_power_state_t power = openmbot_power_state();
        const bool chassis_on = power.valid && power.result.chassis != PS_CHASSIS_OFF;
        present |= MAV_SYS_STATUS_SENSOR_PROPULSION | MAV_SYS_STATUS_SENSOR_PROXIMITY;
        health |= chassis_on ? (MAV_SYS_STATUS_SENSOR_PROPULSION | MAV_SYS_STATUS_SENSOR_PROXIMITY) : 0;
        if (fresh && power.valid) {
            charge_state = power.result.supply == PS_SUPPLY_USB_CHARGING ? MAV_BATTERY_CHARGE_STATE_CHARGING
                : power.result.level == PS_LEVEL_CRITICAL ? MAV_BATTERY_CHARGE_STATE_CRITICAL
                : power.result.level == PS_LEVEL_LOW ? MAV_BATTERY_CHARGE_STATE_LOW : MAV_BATTERY_CHARGE_STATE_OK;
        }
    }
    #endif
    #if OPENMBOT_ESTIMATION && OPENMBOT_IMU
    present |= MAV_SYS_STATUS_SENSOR_3D_GYRO;
    health |= gyro_healthy() ? MAV_SYS_STATUS_SENSOR_3D_GYRO : 0;
    #endif
    if (sys_status) {
        mavlink_msg_sys_status_pack(SYSTEM_ID, MAV_COMP_ID_AUTOPILOT1, &out_message,
            present, present, health, 0, fresh ? (uint16_t)mv : UINT16_MAX, -1,
            fresh ? battery_percent(mv) : -1, 0, 0, 0, 0, 0, 0, 0, 0, 0);
        batch_message();
    }
    if (battery_status) {
        uint16_t voltages[10];
        for (unsigned i = 0; i < 10; ++i) {
            voltages[i] = UINT16_MAX;
        }
        if (fresh) {
            voltages[0] = (uint16_t)mv;
        }
        mavlink_msg_battery_status_pack(SYSTEM_ID, MAV_COMP_ID_AUTOPILOT1, &out_message,
            0, MAV_BATTERY_FUNCTION_ALL, MAV_BATTERY_TYPE_LION, INT16_MAX, voltages, -1, -1, -1,
            fresh ? battery_percent(mv) : -1, 0, charge_state, NULL,
            MAV_BATTERY_MODE_UNKNOWN, 0);
        batch_message();
    }
}

static void send_wheels(int64_t now_us) {
    core_sample_t wheels[2];
    openmbot_core_snapshot(MBUILD_LEFT_ENCODER, 2, wheels);
    for (unsigned i = 0; i < 2; ++i) {
        if (!openmbot_core_sample_current(MBUILD_LEFT_ENCODER + i, &wheels[i], now_us)
                || wheels[i].result != MBUILD_SAMPLE) {
            return;
        }
    }
    double distance[16] = {
        wheels[0].angle_rad * WHEEL_RADIUS_M,
        wheels[1].angle_rad * WHEEL_RADIUS_M,
    };
    int64_t stamp = wheels[0].stamp_us > wheels[1].stamp_us ? wheels[0].stamp_us : wheels[1].stamp_us;
    mavlink_msg_wheel_distance_pack(SYSTEM_ID, MAV_COMP_ID_AUTOPILOT1, &out_message,
        (uint64_t)stamp, 2, distance);
    batch_message();
}

#if OPENMBOT_ESTIMATION
// Odometry (fused once the gyro has latched, else wheel-only) in MAV_FRAME_LOCAL_FRD (x forward, y
// right, z down). The estimator's y and counter-clockwise yaw are negated; velocity is in
// MAV_FRAME_BODY_FRD. Unknown covariance is NaN in the first element. Sent immediately (never
// batched), with one locked snapshot so the wheel and fusion structs cannot mix generations.
static void send_odometry(int64_t now_us, int64_t *sent_stamp_us) {
    openmbot_estimation_t state;
    openmbot_fusion_t fusion;
    openmbot_attitude_t att;
    openmbot_estimation_pose_read(&state, &fusion, &att);
    const bool wheels_fresh = state.valid && now_us - state.oldest_receipt_us <= 80000;
    if (!wheels_fresh) {
        // Keep reporting orientation while held or while the chassis is off.
        // The last wheel-derived position stays fixed until a fresh pair arrives.
        att = openmbot_attitude_read();
    }
    const bool tilt = att.valid && att.time_us > 0 && now_us - att.time_us <= 80000;
    const int64_t stamp = wheels_fresh ? state.time_us : (tilt ? att.time_us : 0);
    if (stamp <= *sent_stamp_us) {
        return;
    }
    const bool use_fused = fusion.gyro_valid;
    const float x = use_fused ? att.x_m : state.x_m;
    const float y = use_fused ? att.y_m : state.y_m;
    const float z_up = use_fused ? att.z_m : 0.0f;
    const float yaw = use_fused ? fusion.fyaw_rad : state.yaw_rad;
    const float w = use_fused ? fusion.fw_rps : state.w_rps;
    float q[4];
    if (tilt) {
        // Change both frames from FLU to FRD, keeping the quaternion through the wire.
        q[0] = att.q[0];
        q[1] = att.q[1];
        q[2] = -att.q[2];
        q[3] = -att.q[3];
    } else {
        attitude_quaternion(0.0f, 0.0f, -yaw, q);
    }
    // Honest diagonal (x y z roll pitch yaw): wheel odometry drifts ~3 % of the path (1 sigma), z
    // ~5 % of the path on slopes; roll/pitch ~1.5 deg while the accelerometer is weighted, 4 deg
    // while the gyro carries it; yaw has no absolute reference (grows with the path, 2 deg/m).
    const float path = att.path_m;
    const float pos_var = 1.0e-6f + 0.0009f * path * path;
    const float tilt_sigma = att.weight > 0.2f ? 0.026f : 0.07f;
    float pose_covariance[21];
    for (unsigned i = 0; i < 21; ++i) {
        pose_covariance[i] = NAN;
    }
    pose_covariance[0] = pose_covariance[6] = pos_var;               // x, y
    pose_covariance[11] = (use_fused || tilt) ? 1.0e-6f + 0.0025f * path * path : NAN;  // z
    pose_covariance[15] = pose_covariance[18] = tilt ? tilt_sigma * tilt_sigma : NAN;  // roll, pitch
    pose_covariance[20] = 1.0e-4f + 0.0012f * path * path;           // yaw (0.035 rad per m)
    float velocity_covariance[21];
    for (unsigned i = 0; i < 21; ++i) {
        velocity_covariance[i] = NAN;
    }
    mavlink_msg_odometry_pack(SYSTEM_ID, MAV_COMP_ID_AUTOPILOT1, &out_message,
        (uint64_t)stamp, MAV_FRAME_LOCAL_FRD, MAV_FRAME_BODY_FRD,
        x, -y, -z_up, q,
        state.rate_valid ? state.v_mps : NAN, 0.0f, 0.0f,
        tilt ? att.roll_rate_rps : NAN, tilt ? -att.pitch_rate_rps : NAN, state.rate_valid ? -w : NAN,
        pose_covariance, velocity_covariance, 0, MAV_ESTIMATOR_TYPE_NAIVE, 0);
    if (send_message()) {
        *sent_stamp_us = stamp;
    }
}

#if OPENMBOT_IMU
// SCALED_IMU + ATTITUDE at 50 Hz. Chip axes are ASSUMED robot FLU (x forward, y left, z up with
// accel Z = +1 g flat); the messages are FRD: y and z negated. Gyro Z is bias-corrected and
// sign-matched to the estimator's counter-clockwise yaw.
static void send_imu(int64_t now_us) {
    const openmbot_imu_t imu = openmbot_imu_read();
    if (!imu.ok || imu.gyro_lsb_per_dps <= 0.0f || imu.accel_lsb_per_g <= 0.0f
        || now_us - imu.last_us > 100000) {
        return;
    }
    const openmbot_fusion_t fusion = openmbot_fusion_read();
    const float rad = 0.017453292519943295f / imu.gyro_lsb_per_dps;
    const float ag = 1.0f / imu.accel_lsb_per_g;
    const float ax = imu.ax * ag, ay = imu.ay * ag, az = imu.az * ag;  // g, chip = FLU
    // An invalid gyro (off, stuck, saturated, bias being re-measured) is published as zero rates;
    // SYS_STATUS carries the health bit, so zeros are never mistaken for a real standstill.
    const bool gyro_ok = imu.gyro_valid && !fusion.hold;
    const float gx = gyro_ok ? imu.gx * rad : 0.0f, gy = gyro_ok ? imu.gy * rad : 0.0f;
    const float gz_ccw = gyro_ok
        ? (GYRO_Z_SIGN * imu.gz * rad - fusion.bias_rps) * (float)OPENMBOT_GYRO_YAW_SCALE : 0.0f;
    const uint32_t boot_ms = (uint32_t)(imu.sample_us / 1000);  // acquisition time of the newest sample
    mavlink_msg_scaled_imu_pack(SYSTEM_ID, MAV_COMP_ID_AUTOPILOT1, &out_message, boot_ms,
        (int16_t)(ax * 1000.0f), (int16_t)(-ay * 1000.0f), (int16_t)(-az * 1000.0f),
        (int16_t)(gx * 1000.0f), (int16_t)(-gy * 1000.0f), (int16_t)(-gz_ccw * 1000.0f),
        0, 0, 0, 0);
    batch_message();
    // Roll/pitch come from the fused estimate (attitude_logic.c, gyro-aided, acceleration-compensated,
    // gated): the same state as ODOMETRY. Without it (IMU just started) the raw tilt is sent.
    const openmbot_attitude_t att = openmbot_attitude_read();
    const float roll = att.valid ? att.roll_rad : atan2f(ay, az);
    const float pitch = att.valid ? att.pitch_rad : atan2f(-ax, sqrtf(ay * ay + az * az));  // legacy ATTITUDE tilt
    const float yaw = fusion.gyro_valid && gyro_ok ? -fusion.fyaw_rad : 0.0f;  // FRD: clockwise positive
    mavlink_msg_attitude_pack(SYSTEM_ID, MAV_COMP_ID_AUTOPILOT1, &out_message, boot_ms,
        roll, pitch, yaw, gx, -gy, -gz_ccw);
    batch_message();
}
#endif
#endif

static void send_sonar(int64_t now_us) {
    core_sample_t sonar;
    openmbot_core_snapshot(MBUILD_SONAR, 1, &sonar);
    if (!openmbot_core_sample_current(MBUILD_SONAR, &sonar, now_us) || sonar.result != MBUILD_SAMPLE) {
        return;
    }
    int32_t cm = sonar.wire_value / 10;  // wire value is millimetres
    if (cm < SONAR_MIN_CM) {
        cm = SONAR_MIN_CM;
    } else if (cm > SONAR_MAX_CM) {
        cm = SONAR_MAX_CM;
    }
    mavlink_msg_distance_sensor_pack(SYSTEM_ID, MAV_COMP_ID_AUTOPILOT1, &out_message,
        (uint32_t)(sonar.stamp_us / 1000), SONAR_MIN_CM, SONAR_MAX_CM, (uint16_t)cm,
        MAV_DISTANCE_SENSOR_ULTRASOUND, 0, MAV_SENSOR_ROTATION_NONE, 0, 0, 0, NULL, 0);
    batch_message();
}

static int32_t battery_mv_now(int64_t now_us) {
    core_sample_t battery;
    openmbot_core_snapshot(MBUILD_BATTERY, 1, &battery);
    bool fresh = openmbot_core_sample_current(MBUILD_BATTERY, &battery, now_us)
        && battery.result == MBUILD_SAMPLE;
    return fresh ? battery.wire_value : 0;
}

// Sends a message prepared by the M3 command handler (acks, status text, counters) to the peer.
static void send_prepared(const mavlink_message_t *message) {
    uint16_t length = mavlink_msg_to_send_buffer(out_buffer, message);
    if (length > 0 && sendto(sock, out_buffer, length, 0, (struct sockaddr *)&peer, sizeof(peer)) == (ssize_t)length) {
        ++tx_count;
    }
}

#if OPENMBOT_HW
static bool hw_handle(const mavlink_message_t *message);
#endif

// Stay-awake command (MAV_CMD_USER_1 = 31010, docs/CHECKIN.md): the M3 handler validates and
// acknowledges it unsigned (it only prevents sleep) and calls this hook.
void openmbot_mavlink_cmd_stay_awake(uint32_t seconds) {
    openmbot_power_keep_awake(seconds);
}

// Drains up to 4 datagrams; learns the peer from any valid packet, remembers it for the check-in,
// answers TIMESYNC and hands every valid message to the M3 command handler (stay-awake, signing
// verdict and motion commands, native_mavlink_cmd.c). Returns true when a valid packet arrived.
static bool receive(void) {
    uint8_t datagram[MAVLINK_MAX_PACKET_LEN];
    bool seen = false;
    for (unsigned n = 0; n < 4; ++n) {
        struct sockaddr_in from;
        socklen_t from_length = sizeof(from);
        ssize_t received = recvfrom(sock, datagram, sizeof(datagram), 0, (struct sockaddr *)&from, &from_length);
        if (received <= 0) {
            break;
        }
        for (ssize_t i = 0; i < received; ++i) {
            if (mavlink_parse_char(MAVLINK_COMM_0, datagram[i], &in_message, &in_status) != MAVLINK_FRAMING_OK) {
                continue;
            }
            ++rx_count;
            peer = from;
            have_peer = true;
            last_peer_us = esp_timer_get_time();
            seen = true;
            openmbot_checkin_remember(from.sin_addr.s_addr, ntohs(from.sin_port));
            if (in_message.msgid == MAVLINK_MSG_ID_TIMESYNC) {
                mavlink_timesync_t request;
                mavlink_msg_timesync_decode(&in_message, &request);
                if (request.tc1 == 0) {
                    mavlink_msg_timesync_pack(SYSTEM_ID, MAV_COMP_ID_AUTOPILOT1, &out_message,
                        esp_timer_get_time() * 1000, request.ts1, in_message.sysid, in_message.compid);
                    send_message();
                }
            }
            #if OPENMBOT_HW
            if (hw_handle(&in_message)) {
                continue;  // full reset / peripheral command: answered here
            }
            #endif
            openmbot_mavlink_cmd_handle(&in_message, last_peer_us);
        }
    }
    return seen;
}

static bool wifi_has_ip(void) {
    esp_netif_t *netif = esp_netif_get_handle_from_ifkey("WIFI_STA_DEF");
    esp_netif_ip_info_t info;
    return netif != NULL && esp_netif_get_ip_info(netif, &info) == ESP_OK && info.ip.addr != 0;
}

// Check-in after a deep-sleep timer wake: STANDBY heartbeat plus "checkin <boot count> <battery mV>"
// to the last known ground station (or broadcast), then listen for OPENMBOT_CHECKIN_LISTEN_MS. Any
// packet from a peer (a task is waiting) holds the robot awake for the default stay-awake time.
static void run_checkin(void) {
    uint32_t addr_be;
    uint16_t port;
    peer.sin_port = htons(udp_port);
    peer.sin_addr.s_addr = htonl(INADDR_BROADCAST);
    if (openmbot_checkin_recall(&addr_be, &port)) {
        peer.sin_addr.s_addr = addr_be;
        peer.sin_port = htons(port);
    }
    int64_t now_us = esp_timer_get_time();
    mavlink_msg_heartbeat_pack(SYSTEM_ID, MAV_COMP_ID_AUTOPILOT1, &out_message,
        MAV_TYPE_GROUND_ROVER, MAV_AUTOPILOT_GENERIC, MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, 0, MAV_STATE_STANDBY);
    send_message();
    char text[50];
    snprintf(text, sizeof(text), "checkin %u %d", (unsigned)openmbot_power_deep_sleep_count(),
        (int)battery_mv_now(now_us));
    mavlink_msg_statustext_pack(SYSTEM_ID, MAV_COMP_ID_AUTOPILOT1, &out_message, MAV_SEVERITY_INFO, text, 0, 0);
    send_message();
    int64_t end_us = now_us + (int64_t)OPENMBOT_CHECKIN_LISTEN_MS * 1000;
    while (esp_timer_get_time() < end_us) {
        if (receive()) {
            openmbot_power_keep_awake(OPENMBOT_STAY_AWAKE_DEFAULT_S);
            break;
        }
        vTaskDelay(pdMS_TO_TICKS(TICK_MS));
    }
    if (!have_peer) {
        peer.sin_addr.s_addr = htonl(INADDR_BROADCAST);  // nobody answered: back to broadcast
        peer.sin_port = htons(udp_port);
    }
    openmbot_power_checkin_done();
}

// OPENMBOT_STATE and OPENMBOT_PRESENTATION (mavlink/openmbot.xml): values with no standard message.
// Both copy from published snapshots (fusion, quad colour driver, motion status, presentation
// struct); no I/O and no allocation. Sent only when the content changed, at most every
// CHANGE_MIN_US, and as a keep-alive once per second so a late joiner and a lossy link recover.
enum { CHANGE_MIN_US = 100000, KEEPALIVE_US = 1000000, COLOUR_FRESH_US = 1000000 };

static void send_state(int64_t now_us, int64_t *last_sent_us, uint8_t *last_key) {
    uint8_t colour[4] = {0};
    int64_t colour_us = 0;
    uint32_t colour_sequence = 0;
    bool colour_any = quad_color_read(&g_quad_color, colour, &colour_us, &colour_sequence);
    bool colour_valid = colour_any && now_us - colour_us < COLOUR_FRESH_US;
    #if OPENMBOT_HW
    colour_valid = colour_valid && !openmbot_power_chassis_off();  // unpowered mBuild chain: unavailable
    #endif
    if (!colour_valid) {
        memset(colour, 0, sizeof(colour));
    }
    const openmbot_presentation_t present = openmbot_presentation_read();
    openmbot_motion_status_t motion = openmbot_motion_status();
    float yaw_gyro = 0.0f;
    bool gyro_valid = false;
    #if OPENMBOT_ESTIMATION
    const openmbot_fusion_t fusion = openmbot_fusion_read();
    gyro_valid = fusion.gyro_valid && fusion.gyro_fresh && gyro_healthy();
    yaw_gyro = gyro_valid ? -fusion.gyaw_rad : 0.0f;  // FRD: clockwise positive
    #endif
    const uint8_t flags = (motion.driving ? 1 : 0) | (motion.owner != 0 ? 2 : 0) | (colour_valid ? 4 : 0)
        | (gyro_valid ? 8 : 0) | (motion.maintenance ? 16 : 0);
    // Change key: gyro yaw at 0.1 degree, colour, light, stop reason, flags. Packed for a memcmp.
    uint8_t key[12];
    const int16_t yaw_tenth = (int16_t)(yaw_gyro * (1800.0f / 3.14159265f));
    memcpy(key, &yaw_tenth, 2);
    memcpy(key + 2, colour, 4);
    key[6] = present.quad_valid ? present.quad_mode : 255;
    key[7] = (uint8_t)motion.stop;
    key[8] = flags;
    const int64_t since = now_us - *last_sent_us;
    if ((memcmp(key, last_key, 9) == 0 || since < CHANGE_MIN_US) && since < KEEPALIVE_US) {
        return;
    }
    memcpy(last_key, key, 9);
    *last_sent_us = now_us;
    mavlink_msg_openmbot_state_pack(SYSTEM_ID, MAV_COMP_ID_AUTOPILOT1, &out_message,
        (uint32_t)(now_us / 1000), yaw_gyro, colour, key[6], key[7], flags);
    batch_message();
}

#if OPENMBOT_HW
// Hardware layer (docs/POWER.md): the full reset (MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN param1 = 3) and the peripheral
// command are handled here, before native_mavlink_cmd.c, which keeps its motion-only scope. The signing verdict
// is read from the same shared signing state as there; acknowledgements are signed the same way.
static void hw_ack(const mavlink_command_long_t *command, const mavlink_message_t *message, uint8_t result,
        mavcmd_reason_t reason, bool sign) {
    mavlink_signing_t *signing = mavlink_get_channel_status(MAVLINK_COMM_0)->signing;
    sign = sign && signing != NULL && signing->timestamp != 0;
    if (sign) {
        signing->flags |= MAVLINK_SIGNING_FLAG_SIGN_OUTGOING;
    }
    mavlink_msg_command_ack_pack(SYSTEM_ID, MAV_COMP_ID_AUTOPILOT1, &out_message, command->command, result, 0,
        reason, message->sysid, message->compid);
    if (signing != NULL) {
        signing->flags &= (uint8_t)~MAVLINK_SIGNING_FLAG_SIGN_OUTGOING;
    }
    send_message();
}

static bool hw_handle(const mavlink_message_t *message) {
    if (message->msgid != MAVLINK_MSG_ID_COMMAND_LONG) {
        return false;
    }
    mavlink_command_long_t command;
    mavlink_msg_command_long_decode(message, &command);
    const bool for_us = (command.target_system == SYSTEM_ID || command.target_system == 0)
        && (command.target_component == MAV_COMP_ID_AUTOPILOT1 || command.target_component == 0);
    const bool full_reset = command.command == MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN
        && command.param1 == (float)OPENMBOT_REBOOT_FULL;
    if (!for_us || !(full_reset || openmbot_hw_command_known(command.command))) {
        return false;
    }
    mavlink_signing_t *signing = mavlink_get_channel_status(MAVLINK_COMM_0)->signing;
    const bool flagged = (message->incompat_flags & MAVLINK_IFLAG_SIGNED) != 0;
    const bool authentic = flagged && signing != NULL && signing->last_status == MAVLINK_SIGNING_STATUS_OK;
    if (signing != NULL) {
        signing->last_status = MAVLINK_SIGNING_STATUS_NONE;
    }
    mavcmd_reason_t reason = MAVCMD_OK;
    if (!openmbot_mavlink_cmd_health().signing) {
        reason = MAVCMD_NO_KEY;
    } else if (!authentic) {
        reason = MAVCMD_UNSIGNED;
    } else if (full_reset) {
        if (command.param2 != 0.0f || command.param3 != 0.0f) {
            reason = MAVCMD_BAD_PARAMS;
        } else if (!openmbot_hw_reset_request_level(OPENMBOT_REBOOT_FULL)) {
            reason = MAVCMD_ARMED;  // armed, driving or a reset already runs
        }
    } else {
        const hwcmd_result_t result = openmbot_hw_command(command.command, command.param1, command.param2,
            command.param3, command.param4, command.param5);
        reason = result == HWCMD_OK ? MAVCMD_OK : result == HWCMD_BAD_PARAMS ? MAVCMD_BAD_PARAMS
            : result == HWCMD_BUSY ? MAVCMD_ARMED : MAVCMD_UNSUPPORTED;
    }
    hw_ack(&command, message, reason == MAVCMD_OK ? MAV_RESULT_ACCEPTED
        : reason == MAVCMD_ARMED ? MAV_RESULT_TEMPORARILY_REJECTED : MAV_RESULT_DENIED, reason, authentic);
    return true;
}

// OPENMBOT_HW (mavlink/openmbot.xml): shield state, the last reset record and every peripheral's real state.
// Copies published snapshots only. On change at most every 200 ms, otherwise once per second. A shield that needs
// a power cycle also gets a CRITICAL STATUSTEXT with the instruction every 10 s, so a ground station that joins
// late still tells the user what to do.
static void send_hw(int64_t now_us, int64_t *last_sent_us, uint32_t *last_key, int64_t *last_text_us) {
    const shield_status_t shield = openmbot_shield_status();
    const peripherals_snapshot_t periph = openmbot_peripherals_snapshot();
    hw_reset_record_t record;
    const bool have_record = openmbot_hw_last_reset(&record);
    uint8_t actual[12] = {0}, mode[12] = {0};
    uint32_t key = (uint32_t)shield.state | (shield.needs_power_cycle ? 8u : 0u) | ((uint32_t)shield.attempts << 4);
    for (int i = 0; i < PERIPH_COUNT; ++i) {
        actual[i] = (uint8_t)periph.actual[i];
        mode[i] = (uint8_t)periph.mode[i];
        key = key * 31u + actual[i] * 3u + mode[i];
    }
    // Index 11 is reserved for colour-sensor LED brightness. 255 = unsupported.
    actual[11] = 255;
    mode[11] = 0;
    key = key * 31u + periph.cpu_mhz + openmbot_hw_reset_running();
    const int64_t since = now_us - *last_sent_us;
    if (shield.needs_power_cycle && now_us - *last_text_us >= 10000000) {
        *last_text_us = now_us;
        mavlink_msg_statustext_pack(SYSTEM_ID, MAV_COMP_ID_AUTOPILOT1, &out_message, MAV_SEVERITY_CRITICAL,
            SHIELD_POWER_CYCLE_TEXT, 0, 0);
        batch_message();
    }
    if ((key == *last_key || since < 200000) && since < KEEPALIVE_US) {
        return;
    }
    *last_key = key;
    *last_sent_us = now_us;
    const uint8_t flags = (shield.needs_power_cycle ? 1 : 0) | (shield.chassis_used ? 2 : 0)
        | (shield.chassis_mv >= 0 ? 4 : 0) | (openmbot_hw_reset_running() ? 8 : 0);
    uint8_t power_level = 0;
    #if OPENMBOT_POWER
    power_level = (uint8_t)openmbot_power_level();
    #endif
    mavlink_msg_openmbot_hw_pack(SYSTEM_ID, MAV_COMP_ID_AUTOPILOT1, &out_message, (uint32_t)(now_us / 1000),
        have_record ? hw_reset_mask(&record, HW_RES_OK) : 0, have_record ? hw_reset_mask(&record, HW_RES_FAILED) : 0,
        shield.since_ms, (int16_t)shield.chassis_mv, periph.cpu_mhz, (uint8_t)shield.state, flags, shield.attempts,
        have_record ? record.level : 0, have_record ? record.seq : 0, power_level, actual, mode);
    batch_message();
}

// OPENMBOT_POST (docs/SELFTEST.md): the power-on self-test record, on change and every 5 s, plus its one-line summary
// as STATUSTEXT. The summary goes out at once (broadcast until a peer speaks) and again every 5 s, at most 12 times,
// until a peer has received it, so a ground station that joins late still sees it.
static void send_post(int64_t now_us, int64_t *last_sent_us, uint32_t *last_key, int64_t *last_text_us,
        unsigned *text_tries) {
    selftest_record_t record;
    if (!openmbot_selftest_record(&record)) {
        return;
    }
    char text[51];
    uint8_t severity;
    if (openmbot_selftest_text(text, &severity)) {
        if (have_peer ? true : (*text_tries < 12 && now_us - *last_text_us >= 5000000)) {
            mavlink_msg_statustext_pack(SYSTEM_ID, MAV_COMP_ID_AUTOPILOT1, &out_message, severity, text, 0, 0);
            batch_message();
            *last_text_us = now_us;
            ++*text_tries;
            if (have_peer || *text_tries >= 12) {
                openmbot_selftest_text_sent();
                *text_tries = 0;
            }
        }
    }
    const uint32_t key = record.time_ms ^ ((uint32_t)record.seq << 24) ^ (record.running ? 1u : 0u);
    const int64_t since = now_us - *last_sent_us;
    if (key == *last_key && since < 5000000) {
        return;
    }
    *last_key = key;
    *last_sent_us = now_us;
    mavlink_msg_openmbot_post_pack(SYSTEM_ID, MAV_COMP_ID_AUTOPILOT1, &out_message, record.time_ms, record.outcome,
        record.trigger, (record.motors ? 1 : 0) | (record.running ? 2 : 0), record.seq, record.counts.ok,
        record.counts.warn, record.counts.fail, record.counts.skipped, record.result, record.reason);
    batch_message();
}

// OPENMBOT_POWER (mavlink/openmbot.xml, docs/POWER.md "Power state"): copies the power-state snapshot. On change at
// most every 200 ms, otherwise once per second. Transition STATUSTEXTs queued by the model go out here too.
static void send_power(int64_t now_us, int64_t *last_sent_us, uint32_t *last_key) {
    char text[51];
    int severity;
    while ((severity = openmbot_power_take_message(text, sizeof(text))) >= 0) {
        mavlink_msg_statustext_pack(SYSTEM_ID, MAV_COMP_ID_AUTOPILOT1, &out_message, (uint8_t)severity, text, 0, 0);
        batch_message();
    }
    const openmbot_power_state_t p = openmbot_power_state();
    if (!p.valid) {
        return;
    }
    const ps_result_t *r = &p.result;
    uint8_t raw[8];
    uint8_t mask = 0;
    for (unsigned i = 0; i < 5; ++i) {
        const bool have = p.getter[i] >= 0 && p.getter_age_ms[i] <= 5000;
        raw[i] = have ? (uint8_t)p.getter[i] : 255;
        mask |= have ? 1u << i : 0u;
    }
    const bool have123 = p.getter[5] >= 0 && p.getter_age_ms[5] <= 5000;
    for (unsigned i = 0; i < 3; ++i) {
        raw[5 + i] = have123 ? p.getter123[i] : 255;
    }
    mask |= have123 ? 0xE0u : 0u;
    uint32_t key = (uint32_t)r->op | (uint32_t)r->supply << 4 | (uint32_t)r->chassis << 6 | (uint32_t)r->usb << 8
        | (uint32_t)r->level << 10 | (uint32_t)(r->battery_percent + 1) << 13 | mask << 21;
    for (unsigned i = 0; i < 8; ++i) {
        key = key * 31u + raw[i];
    }
    key = key * 31u + (uint32_t)r->battery_mv + r->evidence + r->conflicts;
    const int64_t since = now_us - *last_sent_us;
    if ((key == *last_key || since < 200000) && since < KEEPALIVE_US) {
        return;
    }
    *last_key = key;
    *last_sent_us = now_us;
    const ps_motion_block_t block = ps_motion_block(r);
    const uint8_t flags = (r->chassis_conflict ? 1 : 0) | (r->trend_valid ? 2 : 0)
        | (block == PS_MOTION_CHASSIS_OFF ? 4 : 0) | (block == PS_MOTION_BATTERY_CRITICAL ? 8 : 0);
    const uint32_t link_age_s = p.usb_link_age_ms == UINT32_MAX ? 65535u : p.usb_link_age_ms / 1000u;
    mavlink_msg_openmbot_power_pack(SYSTEM_ID, MAV_COMP_ID_AUTOPILOT1, &out_message, (uint32_t)(now_us / 1000),
        r->evidence, r->conflicts, p.since_ms, r->battery_mv < 0 ? UINT16_MAX : (uint16_t)r->battery_mv,
        r->trend_valid ? r->trend_mv_min : INT16_MAX, (int16_t)p.chassis_mv,
        link_age_s > 65535u ? 65535u : (uint16_t)link_age_s, (uint8_t)r->op, (uint8_t)r->supply,
        (uint8_t)r->chassis, (uint8_t)r->usb, (uint8_t)r->level,
        r->battery_percent < 0 ? 255 : (uint8_t)r->battery_percent, r->confidence, flags, mask, raw);
    batch_message();
}
#endif

static void send_presentation(int64_t now_us, int64_t *last_sent_us, uint32_t *last_key) {
    const openmbot_presentation_t present = openmbot_presentation_read();
    uint8_t brightness = 100;
    #if OPENMBOT_BOARD_IO
    brightness = board_io_brightness();
    #endif
    // Change key: a cheap sum over everything the message carries.
    uint32_t key = present.screen_counter * 2654435761u ^ present.sound_counter * 40503u ^ brightness;
    for (unsigned i = 0; i < sizeof(present.led_rgb); ++i) {
        key = key * 31u + present.led_rgb[i];
    }
    for (unsigned i = 0; i < sizeof(present.eyes); ++i) {
        key = key * 31u + present.eyes[i];
    }
    key = key * 31u + (present.quad_valid ? present.quad_mode : 255);
    const int64_t since = now_us - *last_sent_us;
    if ((key == *last_key || since < CHANGE_MIN_US) && since < KEEPALIVE_US) {
        return;
    }
    *last_key = key;
    *last_sent_us = now_us;
    mavlink_msg_openmbot_presentation_pack(SYSTEM_ID, MAV_COMP_ID_AUTOPILOT1, &out_message,
        (uint32_t)(present.last_us / 1000), present.screen_counter, present.sound_counter,
        present.screen_tag, present.sound_a, present.sound_b, present.led_rgb, present.eyes,
        present.quad_valid ? present.quad_mode : 255, brightness, present.sound_kind,
        (present.led_valid ? 1 : 0) | (present.eyes_valid ? 2 : 0));
    batch_message();
}

static int open_socket(void) {
    int fd = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
    if (fd < 0) {
        return -1;
    }
    int one = 1;
    setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, &one, sizeof(one));
    setsockopt(fd, SOL_SOCKET, SO_BROADCAST, &one, sizeof(one));
    struct sockaddr_in address = {
        .sin_family = AF_INET,
        .sin_port = htons(udp_port),
        .sin_addr.s_addr = htonl(INADDR_ANY),
    };
    if (bind(fd, (struct sockaddr *)&address, sizeof(address)) != 0) {
        close(fd);
        return -1;
    }
    fcntl(fd, F_SETFL, fcntl(fd, F_GETFL, 0) | O_NONBLOCK);
    return fd;
}

typedef struct {
    int64_t period_us;
    int64_t due_us;
} schedule_t;

// Rate profile (docs/GAMEPAD.md): while the Bluetooth radio is powered the Wi-Fi stream is thinned so
// the shared radio has airtime left for Link TCP and the gamepad. Heartbeat and status stay as they are.
#define MAV_BT_PROFILE 1  // 0 keeps the full rates while Bluetooth is on
enum {
    WHEELS_FULL_US = 50000, WHEELS_BT_US = 100000,
    IMU_FULL_US = 40000, IMU_BT_US = 100000,
};

static bool due(schedule_t *entry, int64_t now_us) {
    if (now_us < entry->due_us) {
        return false;
    }
    entry->due_us += entry->period_us;
    if (entry->due_us <= now_us) {  // fell behind: do not burst
        entry->due_us = now_us + entry->period_us;
    }
    return true;
}

// Event ring (events.h, docs/STATUS.md "Visibility"): every new event goes out once as STATUSTEXT; when a peer
// appears the whole ring is sent again, so a host that connects later still gets what happened at boot. At most
// four per pass. Also OM_IRAM / OM_IFREE (NAMED_VALUE_INT, 1 Hz): largest free block and total free internal RAM.
static void send_events(int64_t now_us, uint32_t *next, bool *was_peer, int64_t *mem_sent_us) {
    if (have_peer && !*was_peer) {
        *next = openmbot_event_oldest();
    }
    *was_peer = have_peer;
    if (*next < openmbot_event_oldest()) {
        *next = openmbot_event_oldest();
    }
    for (unsigned sent = 0; sent < 4 && *next < openmbot_event_posted(); ++*next) {
        ev_entry_t entry;
        if (!openmbot_event_get(*next, &entry)) {
            continue;
        }
        mavlink_msg_statustext_pack(SYSTEM_ID, MAV_COMP_ID_AUTOPILOT1, &out_message, entry.severity, entry.text, 0, 0);
        send_message();
        ++sent;
    }
    if (have_peer && now_us - *mem_sent_us >= 1000000) {
        *mem_sent_us = now_us;
        const openmbot_mem_t mem = openmbot_mem_snapshot();
        mavlink_msg_named_value_int_pack(SYSTEM_ID, MAV_COMP_ID_AUTOPILOT1, &out_message, (uint32_t)(now_us / 1000),
            "om_iram", (int32_t)mem.internal_largest);
        send_message();
        mavlink_msg_named_value_int_pack(SYSTEM_ID, MAV_COMP_ID_AUTOPILOT1, &out_message, (uint32_t)(now_us / 1000),
            "om_ifree", (int32_t)mem.internal_free);
        send_message();
        #if OPENMBOT_AUDIO
        // Speaker data pin in use (-1 unset) and the outcome of the last MAV_CMD_USER_4 test (-1 while it runs).
        mavlink_msg_named_value_int_pack(SYSTEM_ID, MAV_COMP_ID_AUTOPILOT1, &out_message, (uint32_t)(now_us / 1000),
            "om_spkpin", (int32_t)openmbot_audio_dout());
        send_message();
        mavlink_msg_named_value_int_pack(SYSTEM_ID, MAV_COMP_ID_AUTOPILOT1, &out_message, (uint32_t)(now_us / 1000),
            "om_spkerr", (int32_t)openmbot_audio_test_result());
        send_message();
        #endif
    }
}

#if OPENMBOT_SLAM
// SLAM test release (docs/SLAM.md): OPENMBOT_SLAM_STATE and OPENMBOT_SLAM_WALL, low priority. Both read only the worker's published snapshot
// (slam_svc_read); nothing here calls into the SLAM state. Skipped for a tick when this tick's batch is already half full.
enum { SLAM_STATE_US = 500000, SLAM_STATE_IDLE_US = 2000000, SLAM_STATE_MIN_US = 100000, SLAM_WALL_US = 200000 };
static SLAM_BSS slam_snap_t slam_view, slam_cycle;
static unsigned slam_wall_next;
static bool slam_cycle_valid;

static void send_slam(int64_t now_us, int64_t *state_sent_us, int64_t *wall_sent_us, uint32_t *state_key) {
    if (batch_len > BATCH_MAX_LEN / 2) {
        return;
    }
    const bool due_state = now_us - *state_sent_us >= SLAM_STATE_MIN_US;
    if (due_state) {
        if (slam_svc_read(&slam_view)) {
            const bool on = (slam_view.flags & SLAM_FLAG_ENABLED) != 0;
            if (slam_cycle_valid && slam_cycle.map_generation != slam_view.map_generation) {
                slam_cycle_valid = false;
            }
            const uint32_t key = ((uint32_t)slam_view.flags | (uint32_t)slam_view.map_generation << 8) ^ (slam_view.sweeps * 2654435761u);
            const int64_t period = on ? SLAM_STATE_US : SLAM_STATE_IDLE_US;
            if (now_us - *state_sent_us >= period || key != *state_key) {
                *state_key = key;
                *state_sent_us = now_us;
                const slam_snap_t *v = &slam_view;
                mavlink_msg_openmbot_slam_state_pack(SYSTEM_ID, MAV_COMP_ID_AUTOPILOT1, &out_message, v->time_us, v->pose_time_us, v->x, v->y,
                    v->yaw, v->cov_x, v->cov_y, v->cov_yaw, v->wheel_scale, v->gyro_bias, v->cpu_us_per_s, v->sweeps, v->closures,
                    v->rejected, v->ring_drops, v->bracket_rejects, v->map_generation, v->walls, v->wall_cycle, v->stack_free_bytes,
                    v->frame_id, v->flags);
                batch_message();
            }
        }
    }
    if (now_us - *wall_sent_us < SLAM_WALL_US) {
        return;
    }
    if (!slam_cycle_valid || slam_wall_next >= slam_cycle.walls) {   // a cycle is complete (or none yet): snapshot the list again
        slam_cycle_valid = slam_svc_read(&slam_cycle) != 0 && slam_cycle.walls > 0;
        slam_wall_next = 0;
    }
    if (!slam_cycle_valid) {
        *wall_sent_us = now_us;
        return;
    }
    *wall_sent_us = now_us;
    const slam_snap_wall_t *w = &slam_cycle.wall[slam_wall_next];
    mavlink_msg_openmbot_slam_wall_pack(SYSTEM_ID, MAV_COMP_ID_AUTOPILOT1, &out_message, slam_cycle.time_us, w->last_obs_us, w->x0, w->y0,
        w->x1, w->y1, w->obs, slam_cycle.map_generation, slam_cycle.wall_cycle, (uint8_t)slam_wall_next,
        (uint8_t)(slam_cycle.walls > 255 ? 255 : slam_cycle.walls), w->k, slam_cycle.frame_id);
    batch_message();
    ++slam_wall_next;
}
#endif

#if OPENMBOT_CONTACT
// IMU contact detector (docs/CONTACT.md "Telemetry"): OPENMBOT_CONTACT_EVENT, low priority. A new event leaves on the first tick with room in the
// batch; the latest event is then repeated about once a second for CONTACT_RECENT_US so a client that missed it (a lost datagram) still
// gets it. Reads only the producer's single-slot snapshot.
enum { CONTACT_REPEAT_US = 1000000, CONTACT_RECENT_US = 10000000 };

static void send_contact(int64_t now_us, int64_t *sent_us, uint32_t *sent_seq) {
    if (batch_len > BATCH_MAX_LEN / 2) {
        return;  // congested: a new event is retried on the next tick, a repeat is skipped
    }
    contact_wire_event_t e;
    if (!contact_feed_event_read(&e)) {
        return;
    }
    if (e.seq == *sent_seq && (now_us - *sent_us < CONTACT_REPEAT_US || now_us - e.detect_us > CONTACT_RECENT_US)) {
        return;
    }
    *sent_seq = e.seq;
    *sent_us = now_us;
    mavlink_msg_openmbot_contact_event_pack(SYSTEM_ID, MAV_COMP_ID_AUTOPILOT1, &out_message, (uint64_t)e.time_us, e.seq, e.peak_decel, e.jerk,
        e.dv, e.confidence, e.sonar_range, e.speed, e.direction, e.sonar_state, e.flags);
    batch_message();
}
#endif

static void serve(void *arg) {
    schedule_t heartbeat = {1000000, 0};
    schedule_t status = {1000000, 100000};
    schedule_t wheels = {WHEELS_FULL_US, 0};
    schedule_t sonar = {100000, 30000};
    #if OPENMBOT_ESTIMATION
    int64_t pose_stamp_sent_us = 0;
    #endif
    #if OPENMBOT_IMU
    schedule_t imu_stream = {IMU_FULL_US, 5000};
    #endif
    int64_t state_sent_us = 0, present_sent_us = 0;
    #if OPENMBOT_HW
    int64_t hw_sent_us = 0, hw_text_us = 0, post_sent_us = 0, post_text_us = 0;
    uint32_t hw_key = 0, post_key = 0;
    unsigned post_tries = 0;
    int64_t power_sent_us = 0;
    uint32_t power_key = 0;
    #endif
    #if OPENMBOT_CONTACT
    int64_t contact_sent_us = 0;
    uint32_t contact_sent_seq = 0;
    #endif
    #if OPENMBOT_SLAM
    int64_t slam_state_sent_us = 0, slam_wall_sent_us = 0;
    uint32_t slam_key = 0;
    #endif
    uint32_t event_next = 0;
    bool event_was_peer = false;
    int64_t mem_sent_us = 0;
    uint32_t heartbeat_owner = 0;
    uint8_t state_key[12] = {0};
    uint32_t present_key = 0;
    for (;;) {
        if (sock < 0) {
            // Wi-Fi may not be up yet: retry until the stack accepts the bind.
            sock = open_socket();
            if (sock < 0) {
                vTaskDelay(pdMS_TO_TICKS(500));
                continue;
            }
        }
        if (openmbot_power_checkin_pending() && wifi_has_ip()) {
            run_checkin();
        }
        receive();
        int64_t now_us = esp_timer_get_time();
        openmbot_mavlink_cmd_poll(now_us);  // M3 silence watchdog, before any early continue
        #if OPENMBOT_GAMEPAD
        bool want_bt = MAV_BT_PROFILE && openmbot_gamepad_radio_busy();
        if (want_bt != bt_profile) {
            bt_profile = want_bt;
            wheels.period_us = want_bt ? WHEELS_BT_US : WHEELS_FULL_US;
            #if OPENMBOT_IMU
            imu_stream.period_us = want_bt ? IMU_BT_US : IMU_FULL_US;
            #endif
        }
        #endif
        if (have_peer && now_us - last_peer_us > PEER_TIMEOUT_US) {
            // Ground station gone: back to the broadcast heartbeat only.
            have_peer = false;
            peer.sin_addr.s_addr = htonl(INADDR_BROADCAST);
            peer.sin_port = htons(udp_port);
        }
        // Owner changes (arm, stop, expiry, another protocol) go out at once, not at the next 1 Hz beat, so a
        // host's status_flags() is never a second out of date.
        uint32_t owner_now = (uint32_t)openmbot_motion_status().owner;
        if (due(&heartbeat, now_us) || owner_now != heartbeat_owner) {
            heartbeat_owner = owner_now;
            send_heartbeat();
        }
        const bool streaming = debug_gate_open(DEBUG_GATE_MAVLINK);
        #if OPENMBOT_ESTIMATION
        // A newly published pose goes first, in its own datagram. The command receive,
        // watchdog and authority heartbeat above retain priority.
        if (streaming && have_peer) {
            send_odometry(now_us, &pose_stamp_sent_us);
        } else {
            pose_stamp_sent_us = 0;
        }
        #endif
        send_events(now_us, &event_next, &event_was_peer, &mem_sent_us);
        if (!streaming) {
            // Debug mode: the heartbeat above stays, every other stream is off.
            vTaskDelay(pdMS_TO_TICKS(TICK_MS));
            continue;
        }
        if (!have_peer) {
            // Wi-Fi sends broadcasts at the lowest basic rate; streaming ~150 packets/s as
            // broadcast starved the link (ping 300-760 ms, Link TCP leases expiring). Only the
            // 1 Hz heartbeat is broadcast until a ground station talks to us; streams are unicast.
            vTaskDelay(pdMS_TO_TICKS(TICK_MS));
            continue;
        }
        if (due(&status, now_us)) {
            openmbot_mavlink_cmd_telemetry(now_us);
            send_battery(now_us, true, true);
        }
        if (due(&wheels, now_us)) {
            send_wheels(now_us);
        }
        #if OPENMBOT_IMU
        if (due(&imu_stream, now_us)) {
            send_imu(now_us);
        }
        #endif
        if (due(&sonar, now_us)) {
            send_sonar(now_us);
        }
        send_state(now_us, &state_sent_us, state_key);
        send_presentation(now_us, &present_sent_us, &present_key);
        #if OPENMBOT_HW
        send_hw(now_us, &hw_sent_us, &hw_key, &hw_text_us);
        send_post(now_us, &post_sent_us, &post_key, &post_text_us, &post_tries);
        send_power(now_us, &power_sent_us, &power_key);
        #endif
        #if OPENMBOT_CONTACT
        send_contact(now_us, &contact_sent_us, &contact_sent_seq);
        #endif
        #if OPENMBOT_SLAM
        send_slam(now_us, &slam_state_sent_us, &slam_wall_sent_us, &slam_key);  // last: lowest priority of the tick's packets
        #endif
        flush_batch();  // this tick's scheduled sensor packets leave as one datagram
        ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(TICK_MS));
    }
}

void openmbot_mavlink_pose_ready(void) {
    TaskHandle_t task = mav_handle;
    if (task != NULL) {
        xTaskNotifyGive(task);
    }
}

void openmbot_mavlink_start(uint16_t port, const uint8_t *psk) {
    if (started) {
        return;
    }
    udp_port = port;
    // Without the Link key (psk NULL) only stop is accepted; arm, drive and reboot are refused.
    openmbot_mavlink_cmd_init(send_prepared, psk);
    openmbot_mavlink_cmd_attach(mavlink_get_channel_status(MAVLINK_COMM_0));  // this translation unit's parser state
    // Until a peer speaks, telemetry goes to the limited broadcast address on the same port.
    peer = (struct sockaddr_in){
        .sin_family = AF_INET,
        .sin_port = htons(port),
        .sin_addr.s_addr = htonl(INADDR_BROADCAST),
    };
    // One-time stack from the internal heap: the 6144-byte M3 stack as static .bss overflowed
    // dram0_0_seg by 2488 bytes. Never freed; the task loop itself allocates nothing.
    StackType_t *stack = heap_caps_malloc(STACK_BYTES, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    if (stack == NULL) {
        return;
    }
    mav_handle = xTaskCreateStaticPinnedToCore(serve, "mavlink", STACK_BYTES / sizeof(StackType_t), NULL,
        MAV_PRIORITY, stack, &mav_task, MAV_CORE);
    if (mav_handle != NULL) {
        started = true;
    }
}
