/* SPDX-License-Identifier: MIT */
// MAVLink 2 stage M1: heartbeat and read-only telemetry over UDP, see docs/MAVLINK.md.
// All framing comes from the upstream generated library in third_party/mavlink.

#include <errno.h>
#include <fcntl.h>
#include <math.h>
#include <string.h>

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
#pragma GCC diagnostic pop

#include "core_state.h"
#include "debug_gates.h"
#include "motion.h"
#if OPENMBOT_ESTIMATION
#include "estimation.h"
#if OPENMBOT_IMU
#include "imu.h"
#endif
#endif
#if OPENMBOT_GAMEPAD
#include "gamepad.h"
#endif
#include "native_mavlink.h"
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
static TaskHandle_t mav_handle;
static StackType_t mav_stack[STACK_BYTES / sizeof(StackType_t)];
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

static void send_message(void) {
    uint16_t length = mavlink_msg_to_send_buffer(out_buffer, &out_message);
    // Nonblocking: a full queue drops this sample, the next period replaces it.
    if (sendto(sock, out_buffer, length, 0, (struct sockaddr *)&peer, sizeof(peer)) == (ssize_t)length) {
        ++tx_count;
    }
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

static void send_battery(int64_t now_us, bool sys_status, bool battery_status) {
    core_sample_t battery;
    openmbot_core_snapshot(MBUILD_BATTERY, 1, &battery);
    bool fresh = openmbot_core_sample_current(MBUILD_BATTERY, &battery, now_us)
        && battery.result == MBUILD_SAMPLE;
    int32_t mv = fresh ? battery.wire_value : 0;
    uint32_t sensors = fresh ? MAV_SYS_STATUS_SENSOR_BATTERY : 0;
    if (sys_status) {
        mavlink_msg_sys_status_pack(SYSTEM_ID, MAV_COMP_ID_AUTOPILOT1, &out_message,
            sensors, sensors, sensors, 0, fresh ? (uint16_t)mv : UINT16_MAX, -1,
            fresh ? battery_percent(mv) : -1, 0, 0, 0, 0, 0, 0, 0, 0, 0);
        send_message();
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
            fresh ? battery_percent(mv) : -1, 0, MAV_BATTERY_CHARGE_STATE_UNDEFINED, NULL,
            MAV_BATTERY_MODE_UNKNOWN, 0);
        send_message();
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
    send_message();
}

#if OPENMBOT_ESTIMATION
// Odometry (fused when the gyro is fresh, else wheel-only) in MAV_FRAME_LOCAL_FRD (x forward, y right, z down). The estimator's
// y and counter-clockwise yaw are negated; velocity is in MAV_FRAME_BODY_FRD. Unknown
// covariance is NaN in the first element.
static void send_odometry(int64_t now_us) {
    openmbot_estimation_t state = openmbot_estimation_read();
    if (!state.valid || now_us - state.oldest_receipt_us > 80000) {
        return;
    }
    // Fused (gyro yaw) once the gyro has contributed to the last pair, else wheel-only.
    const openmbot_fusion_t fusion = openmbot_fusion_read();
    const bool use_fused = fusion.gyro_valid && fusion.gyro_fresh;
    const float x = use_fused ? fusion.fx_m : state.x_m;
    const float y = use_fused ? fusion.fy_m : state.y_m;
    const float yaw = use_fused ? fusion.fyaw_rad : state.yaw_rad;
    const float w = use_fused ? fusion.fw_rps : state.w_rps;
    const float half = -0.5f * yaw;
    const float q[4] = {cosf(half), 0.0f, 0.0f, sinf(half)};
    float pose_covariance[21] = {NAN};
    float velocity_covariance[21] = {NAN};
    mavlink_msg_odometry_pack(SYSTEM_ID, MAV_COMP_ID_AUTOPILOT1, &out_message,
        (uint64_t)state.time_us, MAV_FRAME_LOCAL_FRD, MAV_FRAME_BODY_FRD,
        x, -y, 0.0f, q,
        state.rate_valid ? state.v_mps : NAN, 0.0f, 0.0f,
        NAN, NAN, state.rate_valid ? -w : NAN,
        pose_covariance, velocity_covariance, 0, MAV_ESTIMATOR_TYPE_NAIVE, 0);
    send_message();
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
    const float gz_ccw = GYRO_Z_SIGN * imu.gz * rad - fusion.bias_rps;                 // rad/s, CCW positive
    const uint32_t boot_ms = (uint32_t)(imu.sample_us / 1000);  // acquisition time of the newest sample
    mavlink_msg_scaled_imu_pack(SYSTEM_ID, MAV_COMP_ID_AUTOPILOT1, &out_message, boot_ms,
        (int16_t)(ax * 1000.0f), (int16_t)(-ay * 1000.0f), (int16_t)(-az * 1000.0f),
        (int16_t)(imu.gx * rad * 1000.0f), (int16_t)(-imu.gy * rad * 1000.0f), (int16_t)(-gz_ccw * 1000.0f),
        0, 0, 0, 0);
    send_message();
    const float roll = atan2f(ay, az);
    const float pitch = atan2f(ax, sqrtf(ay * ay + az * az));
    const float yaw = fusion.gyro_valid ? -fusion.fyaw_rad : 0.0f;  // FRD: clockwise positive
    mavlink_msg_attitude_pack(SYSTEM_ID, MAV_COMP_ID_AUTOPILOT1, &out_message, boot_ms,
        roll, pitch, yaw, imu.gx * rad, -imu.gy * rad, -gz_ccw);
    send_message();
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
    send_message();
}

// Sends a message prepared by the M3 command handler (acks, status text, counters) to the peer.
static void send_prepared(const mavlink_message_t *message) {
    uint16_t length = mavlink_msg_to_send_buffer(out_buffer, message);
    if (length > 0 && sendto(sock, out_buffer, length, 0, (struct sockaddr *)&peer, sizeof(peer)) == (ssize_t)length) {
        ++tx_count;
    }
}

// Reads a few datagrams; learns the peer from any valid packet, answers TIMESYNC and hands every
// valid message to the M3 command handler (signing verdict and motion commands, native_mavlink_cmd.c).
static void receive(void) {
    uint8_t datagram[MAVLINK_MAX_PACKET_LEN];
    for (unsigned n = 0; n < 4; ++n) {
        struct sockaddr_in from;
        socklen_t from_length = sizeof(from);
        ssize_t received = recvfrom(sock, datagram, sizeof(datagram), 0, (struct sockaddr *)&from, &from_length);
        if (received <= 0) {
            return;
        }
        for (ssize_t i = 0; i < received; ++i) {
            if (mavlink_parse_char(MAVLINK_COMM_0, datagram[i], &in_message, &in_status) != MAVLINK_FRAMING_OK) {
                continue;
            }
            ++rx_count;
            peer = from;
            have_peer = true;
            last_peer_us = esp_timer_get_time();
            if (in_message.msgid == MAVLINK_MSG_ID_TIMESYNC) {
                mavlink_timesync_t request;
                mavlink_msg_timesync_decode(&in_message, &request);
                if (request.tc1 == 0) {
                    mavlink_msg_timesync_pack(SYSTEM_ID, MAV_COMP_ID_AUTOPILOT1, &out_message,
                        esp_timer_get_time() * 1000, request.ts1, in_message.sysid, in_message.compid);
                    send_message();
                }
            }
            openmbot_mavlink_cmd_handle(&in_message, last_peer_us);
        }
    }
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
    ODOMETRY_FULL_US = 50000, ODOMETRY_BT_US = 100000,
    IMU_FULL_US = 20000, IMU_BT_US = 100000,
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

static void serve(void *arg) {
    schedule_t heartbeat = {1000000, 0};
    schedule_t status = {1000000, 100000};
    schedule_t wheels = {WHEELS_FULL_US, 0};
    schedule_t sonar = {100000, 30000};
    #if OPENMBOT_ESTIMATION
    schedule_t odometry = {ODOMETRY_FULL_US, 20000};
    #endif
    #if OPENMBOT_IMU
    schedule_t imu_stream = {IMU_FULL_US, 5000};
    #endif
    for (;;) {
        if (sock < 0) {
            // Wi-Fi may not be up yet: retry until the stack accepts the bind.
            sock = open_socket();
            if (sock < 0) {
                vTaskDelay(pdMS_TO_TICKS(500));
                continue;
            }
        }
        receive();
        int64_t now_us = esp_timer_get_time();
        openmbot_mavlink_cmd_poll(now_us);  // M3 silence watchdog, before any early continue
        #if OPENMBOT_GAMEPAD
        bool want_bt = MAV_BT_PROFILE && openmbot_gamepad_radio_busy();
        if (want_bt != bt_profile) {
            bt_profile = want_bt;
            wheels.period_us = want_bt ? WHEELS_BT_US : WHEELS_FULL_US;
            #if OPENMBOT_ESTIMATION
            odometry.period_us = want_bt ? ODOMETRY_BT_US : ODOMETRY_FULL_US;
            #endif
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
        if (due(&heartbeat, now_us)) {
            send_heartbeat();
        }
        if (!debug_gate_open(DEBUG_GATE_MAVLINK)) {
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
            send_battery(now_us, true, true);
            openmbot_mavlink_cmd_telemetry(now_us);
        }
        if (due(&wheels, now_us)) {
            send_wheels(now_us);
        }
        #if OPENMBOT_ESTIMATION
        if (due(&odometry, now_us)) {
            send_odometry(now_us);
        }
        #endif
        #if OPENMBOT_IMU
        if (due(&imu_stream, now_us)) {
            send_imu(now_us);
        }
        #endif
        if (due(&sonar, now_us)) {
            send_sonar(now_us);
        }
        vTaskDelay(pdMS_TO_TICKS(TICK_MS));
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
    mav_handle = xTaskCreateStaticPinnedToCore(serve, "mavlink", sizeof(mav_stack), NULL,
        MAV_PRIORITY, mav_stack, &mav_task, MAV_CORE);
    if (mav_handle != NULL) {
        started = true;
    }
}
