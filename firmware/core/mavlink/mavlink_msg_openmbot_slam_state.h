#pragma once
// MESSAGE OPENMBOT_SLAM_STATE PACKING

#include <stdint.h>

#define MAVLINK_MSG_ID_OPENMBOT_SLAM_STATE 42260


typedef struct __mavlink_openmbot_slam_state_t {
 uint64_t time_us; /*< [us] Device clock (esp_timer) when the worker published this snapshot.*/
 uint64_t pose_time_us; /*< [us] Device clock of the odometry instant the SLAM pose belongs to (host: map from odom at this time).*/
 float x; /*< [m] Corrected position in the map frame (frame_id).*/
 float y; /*< [m] Corrected position in the map frame.*/
 float yaw; /*< [rad] Corrected yaw in the map frame, counter-clockwise positive, wrapped to +-pi.*/
 float cov_x; /*< [m*m] Covariance diagonal of x.*/
 float cov_y; /*< [m*m] Covariance diagonal of y.*/
 float cov_yaw; /*< [rad*rad] Covariance diagonal of yaw.*/
 float wheel_scale; /*<  Estimated wheel scale, 1.0 nominal.*/
 float gyro_bias; /*< [rad/s] Estimated gyro yaw bias.*/
 uint32_t cpu_us_per_s; /*< [us] Wall time the SLAM task spent working in the last second (includes preemption).*/
 uint32_t sweeps; /*<  Sweeps processed in this generation.*/
 uint32_t closures; /*<  Loop closures in this generation.*/
 uint32_t rejected; /*<  Rejected wall updates in this generation.*/
 uint32_t ring_drops; /*<  Records the producer dropped because the feed ring was full (drop-new), since boot.*/
 uint32_t bracket_rejects; /*<  Sonar samples rejected for lack of a bracketing pose within 150 ms, since boot.*/
 uint16_t map_generation; /*<  Map generation, incremented by RESET, a fresh ENABLE and an automatic session reset; wraps, never 0 while enabled.*/
 uint16_t walls; /*<  Walls in the current generation (the length of the list being broadcast).*/
 uint16_t wall_cycle; /*<  Sequence number of the wall list snapshot being broadcast as OPENMBOT_SLAM_WALL.*/
 uint16_t stack_free_bytes; /*< [bytes] Stack high-water mark of the SLAM task (bytes never used).*/
 uint8_t frame_id; /*<  1 = SLAM map frame of map_generation: origin at the robot position when the generation started, x forward at the start, y left, metres, yaw counter-clockwise.*/
 uint8_t flags; /*<  bit0 enabled, bit1 sweep active (worker applied the begin), bit2 sweep wanted (advisory request of the planner, nothing moves), bit3 pose valid, bit4 feed ring was full in the last second, bit6 sweep auto-ended at the sample cap (latched until the next begin).*/
} mavlink_openmbot_slam_state_t;

#define MAVLINK_MSG_ID_OPENMBOT_SLAM_STATE_LEN 82
#define MAVLINK_MSG_ID_OPENMBOT_SLAM_STATE_MIN_LEN 82
#define MAVLINK_MSG_ID_42260_LEN 82
#define MAVLINK_MSG_ID_42260_MIN_LEN 82

#define MAVLINK_MSG_ID_OPENMBOT_SLAM_STATE_CRC 151
#define MAVLINK_MSG_ID_42260_CRC 151



#if MAVLINK_COMMAND_24BIT
#define MAVLINK_MESSAGE_INFO_OPENMBOT_SLAM_STATE { \
    42260, \
    "OPENMBOT_SLAM_STATE", \
    22, \
    {  { "time_us", NULL, MAVLINK_TYPE_UINT64_T, 0, 0, offsetof(mavlink_openmbot_slam_state_t, time_us) }, \
         { "pose_time_us", NULL, MAVLINK_TYPE_UINT64_T, 0, 8, offsetof(mavlink_openmbot_slam_state_t, pose_time_us) }, \
         { "x", NULL, MAVLINK_TYPE_FLOAT, 0, 16, offsetof(mavlink_openmbot_slam_state_t, x) }, \
         { "y", NULL, MAVLINK_TYPE_FLOAT, 0, 20, offsetof(mavlink_openmbot_slam_state_t, y) }, \
         { "yaw", NULL, MAVLINK_TYPE_FLOAT, 0, 24, offsetof(mavlink_openmbot_slam_state_t, yaw) }, \
         { "cov_x", NULL, MAVLINK_TYPE_FLOAT, 0, 28, offsetof(mavlink_openmbot_slam_state_t, cov_x) }, \
         { "cov_y", NULL, MAVLINK_TYPE_FLOAT, 0, 32, offsetof(mavlink_openmbot_slam_state_t, cov_y) }, \
         { "cov_yaw", NULL, MAVLINK_TYPE_FLOAT, 0, 36, offsetof(mavlink_openmbot_slam_state_t, cov_yaw) }, \
         { "wheel_scale", NULL, MAVLINK_TYPE_FLOAT, 0, 40, offsetof(mavlink_openmbot_slam_state_t, wheel_scale) }, \
         { "gyro_bias", NULL, MAVLINK_TYPE_FLOAT, 0, 44, offsetof(mavlink_openmbot_slam_state_t, gyro_bias) }, \
         { "cpu_us_per_s", NULL, MAVLINK_TYPE_UINT32_T, 0, 48, offsetof(mavlink_openmbot_slam_state_t, cpu_us_per_s) }, \
         { "sweeps", NULL, MAVLINK_TYPE_UINT32_T, 0, 52, offsetof(mavlink_openmbot_slam_state_t, sweeps) }, \
         { "closures", NULL, MAVLINK_TYPE_UINT32_T, 0, 56, offsetof(mavlink_openmbot_slam_state_t, closures) }, \
         { "rejected", NULL, MAVLINK_TYPE_UINT32_T, 0, 60, offsetof(mavlink_openmbot_slam_state_t, rejected) }, \
         { "ring_drops", NULL, MAVLINK_TYPE_UINT32_T, 0, 64, offsetof(mavlink_openmbot_slam_state_t, ring_drops) }, \
         { "bracket_rejects", NULL, MAVLINK_TYPE_UINT32_T, 0, 68, offsetof(mavlink_openmbot_slam_state_t, bracket_rejects) }, \
         { "map_generation", NULL, MAVLINK_TYPE_UINT16_T, 0, 72, offsetof(mavlink_openmbot_slam_state_t, map_generation) }, \
         { "walls", NULL, MAVLINK_TYPE_UINT16_T, 0, 74, offsetof(mavlink_openmbot_slam_state_t, walls) }, \
         { "wall_cycle", NULL, MAVLINK_TYPE_UINT16_T, 0, 76, offsetof(mavlink_openmbot_slam_state_t, wall_cycle) }, \
         { "stack_free_bytes", NULL, MAVLINK_TYPE_UINT16_T, 0, 78, offsetof(mavlink_openmbot_slam_state_t, stack_free_bytes) }, \
         { "frame_id", NULL, MAVLINK_TYPE_UINT8_T, 0, 80, offsetof(mavlink_openmbot_slam_state_t, frame_id) }, \
         { "flags", NULL, MAVLINK_TYPE_UINT8_T, 0, 81, offsetof(mavlink_openmbot_slam_state_t, flags) }, \
         } \
}
#else
#define MAVLINK_MESSAGE_INFO_OPENMBOT_SLAM_STATE { \
    "OPENMBOT_SLAM_STATE", \
    22, \
    {  { "time_us", NULL, MAVLINK_TYPE_UINT64_T, 0, 0, offsetof(mavlink_openmbot_slam_state_t, time_us) }, \
         { "pose_time_us", NULL, MAVLINK_TYPE_UINT64_T, 0, 8, offsetof(mavlink_openmbot_slam_state_t, pose_time_us) }, \
         { "x", NULL, MAVLINK_TYPE_FLOAT, 0, 16, offsetof(mavlink_openmbot_slam_state_t, x) }, \
         { "y", NULL, MAVLINK_TYPE_FLOAT, 0, 20, offsetof(mavlink_openmbot_slam_state_t, y) }, \
         { "yaw", NULL, MAVLINK_TYPE_FLOAT, 0, 24, offsetof(mavlink_openmbot_slam_state_t, yaw) }, \
         { "cov_x", NULL, MAVLINK_TYPE_FLOAT, 0, 28, offsetof(mavlink_openmbot_slam_state_t, cov_x) }, \
         { "cov_y", NULL, MAVLINK_TYPE_FLOAT, 0, 32, offsetof(mavlink_openmbot_slam_state_t, cov_y) }, \
         { "cov_yaw", NULL, MAVLINK_TYPE_FLOAT, 0, 36, offsetof(mavlink_openmbot_slam_state_t, cov_yaw) }, \
         { "wheel_scale", NULL, MAVLINK_TYPE_FLOAT, 0, 40, offsetof(mavlink_openmbot_slam_state_t, wheel_scale) }, \
         { "gyro_bias", NULL, MAVLINK_TYPE_FLOAT, 0, 44, offsetof(mavlink_openmbot_slam_state_t, gyro_bias) }, \
         { "cpu_us_per_s", NULL, MAVLINK_TYPE_UINT32_T, 0, 48, offsetof(mavlink_openmbot_slam_state_t, cpu_us_per_s) }, \
         { "sweeps", NULL, MAVLINK_TYPE_UINT32_T, 0, 52, offsetof(mavlink_openmbot_slam_state_t, sweeps) }, \
         { "closures", NULL, MAVLINK_TYPE_UINT32_T, 0, 56, offsetof(mavlink_openmbot_slam_state_t, closures) }, \
         { "rejected", NULL, MAVLINK_TYPE_UINT32_T, 0, 60, offsetof(mavlink_openmbot_slam_state_t, rejected) }, \
         { "ring_drops", NULL, MAVLINK_TYPE_UINT32_T, 0, 64, offsetof(mavlink_openmbot_slam_state_t, ring_drops) }, \
         { "bracket_rejects", NULL, MAVLINK_TYPE_UINT32_T, 0, 68, offsetof(mavlink_openmbot_slam_state_t, bracket_rejects) }, \
         { "map_generation", NULL, MAVLINK_TYPE_UINT16_T, 0, 72, offsetof(mavlink_openmbot_slam_state_t, map_generation) }, \
         { "walls", NULL, MAVLINK_TYPE_UINT16_T, 0, 74, offsetof(mavlink_openmbot_slam_state_t, walls) }, \
         { "wall_cycle", NULL, MAVLINK_TYPE_UINT16_T, 0, 76, offsetof(mavlink_openmbot_slam_state_t, wall_cycle) }, \
         { "stack_free_bytes", NULL, MAVLINK_TYPE_UINT16_T, 0, 78, offsetof(mavlink_openmbot_slam_state_t, stack_free_bytes) }, \
         { "frame_id", NULL, MAVLINK_TYPE_UINT8_T, 0, 80, offsetof(mavlink_openmbot_slam_state_t, frame_id) }, \
         { "flags", NULL, MAVLINK_TYPE_UINT8_T, 0, 81, offsetof(mavlink_openmbot_slam_state_t, flags) }, \
         } \
}
#endif

/**
 * @brief Pack a openmbot_slam_state message
 * @param system_id ID of this system
 * @param component_id ID of this component (e.g. 200 for IMU)
 * @param msg The MAVLink message to compress the data into
 *
 * @param time_us [us] Device clock (esp_timer) when the worker published this snapshot.
 * @param pose_time_us [us] Device clock of the odometry instant the SLAM pose belongs to (host: map from odom at this time).
 * @param x [m] Corrected position in the map frame (frame_id).
 * @param y [m] Corrected position in the map frame.
 * @param yaw [rad] Corrected yaw in the map frame, counter-clockwise positive, wrapped to +-pi.
 * @param cov_x [m*m] Covariance diagonal of x.
 * @param cov_y [m*m] Covariance diagonal of y.
 * @param cov_yaw [rad*rad] Covariance diagonal of yaw.
 * @param wheel_scale  Estimated wheel scale, 1.0 nominal.
 * @param gyro_bias [rad/s] Estimated gyro yaw bias.
 * @param cpu_us_per_s [us] Wall time the SLAM task spent working in the last second (includes preemption).
 * @param sweeps  Sweeps processed in this generation.
 * @param closures  Loop closures in this generation.
 * @param rejected  Rejected wall updates in this generation.
 * @param ring_drops  Records the producer dropped because the feed ring was full (drop-new), since boot.
 * @param bracket_rejects  Sonar samples rejected for lack of a bracketing pose within 150 ms, since boot.
 * @param map_generation  Map generation, incremented by RESET, a fresh ENABLE and an automatic session reset; wraps, never 0 while enabled.
 * @param walls  Walls in the current generation (the length of the list being broadcast).
 * @param wall_cycle  Sequence number of the wall list snapshot being broadcast as OPENMBOT_SLAM_WALL.
 * @param stack_free_bytes [bytes] Stack high-water mark of the SLAM task (bytes never used).
 * @param frame_id  1 = SLAM map frame of map_generation: origin at the robot position when the generation started, x forward at the start, y left, metres, yaw counter-clockwise.
 * @param flags  bit0 enabled, bit1 sweep active (worker applied the begin), bit2 sweep wanted (advisory request of the planner, nothing moves), bit3 pose valid, bit4 feed ring was full in the last second, bit6 sweep auto-ended at the sample cap (latched until the next begin).
 * @return length of the message in bytes (excluding serial stream start sign)
 */
static inline uint16_t mavlink_msg_openmbot_slam_state_pack(uint8_t system_id, uint8_t component_id, mavlink_message_t* msg,
                               uint64_t time_us, uint64_t pose_time_us, float x, float y, float yaw, float cov_x, float cov_y, float cov_yaw, float wheel_scale, float gyro_bias, uint32_t cpu_us_per_s, uint32_t sweeps, uint32_t closures, uint32_t rejected, uint32_t ring_drops, uint32_t bracket_rejects, uint16_t map_generation, uint16_t walls, uint16_t wall_cycle, uint16_t stack_free_bytes, uint8_t frame_id, uint8_t flags)
{
#if MAVLINK_NEED_BYTE_SWAP || !MAVLINK_ALIGNED_FIELDS
    char buf[MAVLINK_MSG_ID_OPENMBOT_SLAM_STATE_LEN];
    _mav_put_uint64_t(buf, 0, time_us);
    _mav_put_uint64_t(buf, 8, pose_time_us);
    _mav_put_float(buf, 16, x);
    _mav_put_float(buf, 20, y);
    _mav_put_float(buf, 24, yaw);
    _mav_put_float(buf, 28, cov_x);
    _mav_put_float(buf, 32, cov_y);
    _mav_put_float(buf, 36, cov_yaw);
    _mav_put_float(buf, 40, wheel_scale);
    _mav_put_float(buf, 44, gyro_bias);
    _mav_put_uint32_t(buf, 48, cpu_us_per_s);
    _mav_put_uint32_t(buf, 52, sweeps);
    _mav_put_uint32_t(buf, 56, closures);
    _mav_put_uint32_t(buf, 60, rejected);
    _mav_put_uint32_t(buf, 64, ring_drops);
    _mav_put_uint32_t(buf, 68, bracket_rejects);
    _mav_put_uint16_t(buf, 72, map_generation);
    _mav_put_uint16_t(buf, 74, walls);
    _mav_put_uint16_t(buf, 76, wall_cycle);
    _mav_put_uint16_t(buf, 78, stack_free_bytes);
    _mav_put_uint8_t(buf, 80, frame_id);
    _mav_put_uint8_t(buf, 81, flags);

        memcpy(_MAV_PAYLOAD_NON_CONST(msg), buf, MAVLINK_MSG_ID_OPENMBOT_SLAM_STATE_LEN);
#else
    mavlink_openmbot_slam_state_t packet;
    packet.time_us = time_us;
    packet.pose_time_us = pose_time_us;
    packet.x = x;
    packet.y = y;
    packet.yaw = yaw;
    packet.cov_x = cov_x;
    packet.cov_y = cov_y;
    packet.cov_yaw = cov_yaw;
    packet.wheel_scale = wheel_scale;
    packet.gyro_bias = gyro_bias;
    packet.cpu_us_per_s = cpu_us_per_s;
    packet.sweeps = sweeps;
    packet.closures = closures;
    packet.rejected = rejected;
    packet.ring_drops = ring_drops;
    packet.bracket_rejects = bracket_rejects;
    packet.map_generation = map_generation;
    packet.walls = walls;
    packet.wall_cycle = wall_cycle;
    packet.stack_free_bytes = stack_free_bytes;
    packet.frame_id = frame_id;
    packet.flags = flags;

        memcpy(_MAV_PAYLOAD_NON_CONST(msg), &packet, MAVLINK_MSG_ID_OPENMBOT_SLAM_STATE_LEN);
#endif

    msg->msgid = MAVLINK_MSG_ID_OPENMBOT_SLAM_STATE;
    return mavlink_finalize_message(msg, system_id, component_id, MAVLINK_MSG_ID_OPENMBOT_SLAM_STATE_MIN_LEN, MAVLINK_MSG_ID_OPENMBOT_SLAM_STATE_LEN, MAVLINK_MSG_ID_OPENMBOT_SLAM_STATE_CRC);
}

/**
 * @brief Pack a openmbot_slam_state message
 * @param system_id ID of this system
 * @param component_id ID of this component (e.g. 200 for IMU)
 * @param status MAVLink status structure
 * @param msg The MAVLink message to compress the data into
 *
 * @param time_us [us] Device clock (esp_timer) when the worker published this snapshot.
 * @param pose_time_us [us] Device clock of the odometry instant the SLAM pose belongs to (host: map from odom at this time).
 * @param x [m] Corrected position in the map frame (frame_id).
 * @param y [m] Corrected position in the map frame.
 * @param yaw [rad] Corrected yaw in the map frame, counter-clockwise positive, wrapped to +-pi.
 * @param cov_x [m*m] Covariance diagonal of x.
 * @param cov_y [m*m] Covariance diagonal of y.
 * @param cov_yaw [rad*rad] Covariance diagonal of yaw.
 * @param wheel_scale  Estimated wheel scale, 1.0 nominal.
 * @param gyro_bias [rad/s] Estimated gyro yaw bias.
 * @param cpu_us_per_s [us] Wall time the SLAM task spent working in the last second (includes preemption).
 * @param sweeps  Sweeps processed in this generation.
 * @param closures  Loop closures in this generation.
 * @param rejected  Rejected wall updates in this generation.
 * @param ring_drops  Records the producer dropped because the feed ring was full (drop-new), since boot.
 * @param bracket_rejects  Sonar samples rejected for lack of a bracketing pose within 150 ms, since boot.
 * @param map_generation  Map generation, incremented by RESET, a fresh ENABLE and an automatic session reset; wraps, never 0 while enabled.
 * @param walls  Walls in the current generation (the length of the list being broadcast).
 * @param wall_cycle  Sequence number of the wall list snapshot being broadcast as OPENMBOT_SLAM_WALL.
 * @param stack_free_bytes [bytes] Stack high-water mark of the SLAM task (bytes never used).
 * @param frame_id  1 = SLAM map frame of map_generation: origin at the robot position when the generation started, x forward at the start, y left, metres, yaw counter-clockwise.
 * @param flags  bit0 enabled, bit1 sweep active (worker applied the begin), bit2 sweep wanted (advisory request of the planner, nothing moves), bit3 pose valid, bit4 feed ring was full in the last second, bit6 sweep auto-ended at the sample cap (latched until the next begin).
 * @return length of the message in bytes (excluding serial stream start sign)
 */
static inline uint16_t mavlink_msg_openmbot_slam_state_pack_status(uint8_t system_id, uint8_t component_id, mavlink_status_t *_status, mavlink_message_t* msg,
                               uint64_t time_us, uint64_t pose_time_us, float x, float y, float yaw, float cov_x, float cov_y, float cov_yaw, float wheel_scale, float gyro_bias, uint32_t cpu_us_per_s, uint32_t sweeps, uint32_t closures, uint32_t rejected, uint32_t ring_drops, uint32_t bracket_rejects, uint16_t map_generation, uint16_t walls, uint16_t wall_cycle, uint16_t stack_free_bytes, uint8_t frame_id, uint8_t flags)
{
#if MAVLINK_NEED_BYTE_SWAP || !MAVLINK_ALIGNED_FIELDS
    char buf[MAVLINK_MSG_ID_OPENMBOT_SLAM_STATE_LEN];
    _mav_put_uint64_t(buf, 0, time_us);
    _mav_put_uint64_t(buf, 8, pose_time_us);
    _mav_put_float(buf, 16, x);
    _mav_put_float(buf, 20, y);
    _mav_put_float(buf, 24, yaw);
    _mav_put_float(buf, 28, cov_x);
    _mav_put_float(buf, 32, cov_y);
    _mav_put_float(buf, 36, cov_yaw);
    _mav_put_float(buf, 40, wheel_scale);
    _mav_put_float(buf, 44, gyro_bias);
    _mav_put_uint32_t(buf, 48, cpu_us_per_s);
    _mav_put_uint32_t(buf, 52, sweeps);
    _mav_put_uint32_t(buf, 56, closures);
    _mav_put_uint32_t(buf, 60, rejected);
    _mav_put_uint32_t(buf, 64, ring_drops);
    _mav_put_uint32_t(buf, 68, bracket_rejects);
    _mav_put_uint16_t(buf, 72, map_generation);
    _mav_put_uint16_t(buf, 74, walls);
    _mav_put_uint16_t(buf, 76, wall_cycle);
    _mav_put_uint16_t(buf, 78, stack_free_bytes);
    _mav_put_uint8_t(buf, 80, frame_id);
    _mav_put_uint8_t(buf, 81, flags);

        memcpy(_MAV_PAYLOAD_NON_CONST(msg), buf, MAVLINK_MSG_ID_OPENMBOT_SLAM_STATE_LEN);
#else
    mavlink_openmbot_slam_state_t packet;
    packet.time_us = time_us;
    packet.pose_time_us = pose_time_us;
    packet.x = x;
    packet.y = y;
    packet.yaw = yaw;
    packet.cov_x = cov_x;
    packet.cov_y = cov_y;
    packet.cov_yaw = cov_yaw;
    packet.wheel_scale = wheel_scale;
    packet.gyro_bias = gyro_bias;
    packet.cpu_us_per_s = cpu_us_per_s;
    packet.sweeps = sweeps;
    packet.closures = closures;
    packet.rejected = rejected;
    packet.ring_drops = ring_drops;
    packet.bracket_rejects = bracket_rejects;
    packet.map_generation = map_generation;
    packet.walls = walls;
    packet.wall_cycle = wall_cycle;
    packet.stack_free_bytes = stack_free_bytes;
    packet.frame_id = frame_id;
    packet.flags = flags;

        memcpy(_MAV_PAYLOAD_NON_CONST(msg), &packet, MAVLINK_MSG_ID_OPENMBOT_SLAM_STATE_LEN);
#endif

    msg->msgid = MAVLINK_MSG_ID_OPENMBOT_SLAM_STATE;
#if MAVLINK_CRC_EXTRA
    return mavlink_finalize_message_buffer(msg, system_id, component_id, _status, MAVLINK_MSG_ID_OPENMBOT_SLAM_STATE_MIN_LEN, MAVLINK_MSG_ID_OPENMBOT_SLAM_STATE_LEN, MAVLINK_MSG_ID_OPENMBOT_SLAM_STATE_CRC);
#else
    return mavlink_finalize_message_buffer(msg, system_id, component_id, _status, MAVLINK_MSG_ID_OPENMBOT_SLAM_STATE_MIN_LEN, MAVLINK_MSG_ID_OPENMBOT_SLAM_STATE_LEN);
#endif
}

/**
 * @brief Pack a openmbot_slam_state message on a channel
 * @param system_id ID of this system
 * @param component_id ID of this component (e.g. 200 for IMU)
 * @param chan The MAVLink channel this message will be sent over
 * @param msg The MAVLink message to compress the data into
 * @param time_us [us] Device clock (esp_timer) when the worker published this snapshot.
 * @param pose_time_us [us] Device clock of the odometry instant the SLAM pose belongs to (host: map from odom at this time).
 * @param x [m] Corrected position in the map frame (frame_id).
 * @param y [m] Corrected position in the map frame.
 * @param yaw [rad] Corrected yaw in the map frame, counter-clockwise positive, wrapped to +-pi.
 * @param cov_x [m*m] Covariance diagonal of x.
 * @param cov_y [m*m] Covariance diagonal of y.
 * @param cov_yaw [rad*rad] Covariance diagonal of yaw.
 * @param wheel_scale  Estimated wheel scale, 1.0 nominal.
 * @param gyro_bias [rad/s] Estimated gyro yaw bias.
 * @param cpu_us_per_s [us] Wall time the SLAM task spent working in the last second (includes preemption).
 * @param sweeps  Sweeps processed in this generation.
 * @param closures  Loop closures in this generation.
 * @param rejected  Rejected wall updates in this generation.
 * @param ring_drops  Records the producer dropped because the feed ring was full (drop-new), since boot.
 * @param bracket_rejects  Sonar samples rejected for lack of a bracketing pose within 150 ms, since boot.
 * @param map_generation  Map generation, incremented by RESET, a fresh ENABLE and an automatic session reset; wraps, never 0 while enabled.
 * @param walls  Walls in the current generation (the length of the list being broadcast).
 * @param wall_cycle  Sequence number of the wall list snapshot being broadcast as OPENMBOT_SLAM_WALL.
 * @param stack_free_bytes [bytes] Stack high-water mark of the SLAM task (bytes never used).
 * @param frame_id  1 = SLAM map frame of map_generation: origin at the robot position when the generation started, x forward at the start, y left, metres, yaw counter-clockwise.
 * @param flags  bit0 enabled, bit1 sweep active (worker applied the begin), bit2 sweep wanted (advisory request of the planner, nothing moves), bit3 pose valid, bit4 feed ring was full in the last second, bit6 sweep auto-ended at the sample cap (latched until the next begin).
 * @return length of the message in bytes (excluding serial stream start sign)
 */
static inline uint16_t mavlink_msg_openmbot_slam_state_pack_chan(uint8_t system_id, uint8_t component_id, uint8_t chan,
                               mavlink_message_t* msg,
                                   uint64_t time_us,uint64_t pose_time_us,float x,float y,float yaw,float cov_x,float cov_y,float cov_yaw,float wheel_scale,float gyro_bias,uint32_t cpu_us_per_s,uint32_t sweeps,uint32_t closures,uint32_t rejected,uint32_t ring_drops,uint32_t bracket_rejects,uint16_t map_generation,uint16_t walls,uint16_t wall_cycle,uint16_t stack_free_bytes,uint8_t frame_id,uint8_t flags)
{
#if MAVLINK_NEED_BYTE_SWAP || !MAVLINK_ALIGNED_FIELDS
    char buf[MAVLINK_MSG_ID_OPENMBOT_SLAM_STATE_LEN];
    _mav_put_uint64_t(buf, 0, time_us);
    _mav_put_uint64_t(buf, 8, pose_time_us);
    _mav_put_float(buf, 16, x);
    _mav_put_float(buf, 20, y);
    _mav_put_float(buf, 24, yaw);
    _mav_put_float(buf, 28, cov_x);
    _mav_put_float(buf, 32, cov_y);
    _mav_put_float(buf, 36, cov_yaw);
    _mav_put_float(buf, 40, wheel_scale);
    _mav_put_float(buf, 44, gyro_bias);
    _mav_put_uint32_t(buf, 48, cpu_us_per_s);
    _mav_put_uint32_t(buf, 52, sweeps);
    _mav_put_uint32_t(buf, 56, closures);
    _mav_put_uint32_t(buf, 60, rejected);
    _mav_put_uint32_t(buf, 64, ring_drops);
    _mav_put_uint32_t(buf, 68, bracket_rejects);
    _mav_put_uint16_t(buf, 72, map_generation);
    _mav_put_uint16_t(buf, 74, walls);
    _mav_put_uint16_t(buf, 76, wall_cycle);
    _mav_put_uint16_t(buf, 78, stack_free_bytes);
    _mav_put_uint8_t(buf, 80, frame_id);
    _mav_put_uint8_t(buf, 81, flags);

        memcpy(_MAV_PAYLOAD_NON_CONST(msg), buf, MAVLINK_MSG_ID_OPENMBOT_SLAM_STATE_LEN);
#else
    mavlink_openmbot_slam_state_t packet;
    packet.time_us = time_us;
    packet.pose_time_us = pose_time_us;
    packet.x = x;
    packet.y = y;
    packet.yaw = yaw;
    packet.cov_x = cov_x;
    packet.cov_y = cov_y;
    packet.cov_yaw = cov_yaw;
    packet.wheel_scale = wheel_scale;
    packet.gyro_bias = gyro_bias;
    packet.cpu_us_per_s = cpu_us_per_s;
    packet.sweeps = sweeps;
    packet.closures = closures;
    packet.rejected = rejected;
    packet.ring_drops = ring_drops;
    packet.bracket_rejects = bracket_rejects;
    packet.map_generation = map_generation;
    packet.walls = walls;
    packet.wall_cycle = wall_cycle;
    packet.stack_free_bytes = stack_free_bytes;
    packet.frame_id = frame_id;
    packet.flags = flags;

        memcpy(_MAV_PAYLOAD_NON_CONST(msg), &packet, MAVLINK_MSG_ID_OPENMBOT_SLAM_STATE_LEN);
#endif

    msg->msgid = MAVLINK_MSG_ID_OPENMBOT_SLAM_STATE;
    return mavlink_finalize_message_chan(msg, system_id, component_id, chan, MAVLINK_MSG_ID_OPENMBOT_SLAM_STATE_MIN_LEN, MAVLINK_MSG_ID_OPENMBOT_SLAM_STATE_LEN, MAVLINK_MSG_ID_OPENMBOT_SLAM_STATE_CRC);
}

/**
 * @brief Encode a openmbot_slam_state struct
 *
 * @param system_id ID of this system
 * @param component_id ID of this component (e.g. 200 for IMU)
 * @param msg The MAVLink message to compress the data into
 * @param openmbot_slam_state C-struct to read the message contents from
 */
static inline uint16_t mavlink_msg_openmbot_slam_state_encode(uint8_t system_id, uint8_t component_id, mavlink_message_t* msg, const mavlink_openmbot_slam_state_t* openmbot_slam_state)
{
    return mavlink_msg_openmbot_slam_state_pack(system_id, component_id, msg, openmbot_slam_state->time_us, openmbot_slam_state->pose_time_us, openmbot_slam_state->x, openmbot_slam_state->y, openmbot_slam_state->yaw, openmbot_slam_state->cov_x, openmbot_slam_state->cov_y, openmbot_slam_state->cov_yaw, openmbot_slam_state->wheel_scale, openmbot_slam_state->gyro_bias, openmbot_slam_state->cpu_us_per_s, openmbot_slam_state->sweeps, openmbot_slam_state->closures, openmbot_slam_state->rejected, openmbot_slam_state->ring_drops, openmbot_slam_state->bracket_rejects, openmbot_slam_state->map_generation, openmbot_slam_state->walls, openmbot_slam_state->wall_cycle, openmbot_slam_state->stack_free_bytes, openmbot_slam_state->frame_id, openmbot_slam_state->flags);
}

/**
 * @brief Encode a openmbot_slam_state struct on a channel
 *
 * @param system_id ID of this system
 * @param component_id ID of this component (e.g. 200 for IMU)
 * @param chan The MAVLink channel this message will be sent over
 * @param msg The MAVLink message to compress the data into
 * @param openmbot_slam_state C-struct to read the message contents from
 */
static inline uint16_t mavlink_msg_openmbot_slam_state_encode_chan(uint8_t system_id, uint8_t component_id, uint8_t chan, mavlink_message_t* msg, const mavlink_openmbot_slam_state_t* openmbot_slam_state)
{
    return mavlink_msg_openmbot_slam_state_pack_chan(system_id, component_id, chan, msg, openmbot_slam_state->time_us, openmbot_slam_state->pose_time_us, openmbot_slam_state->x, openmbot_slam_state->y, openmbot_slam_state->yaw, openmbot_slam_state->cov_x, openmbot_slam_state->cov_y, openmbot_slam_state->cov_yaw, openmbot_slam_state->wheel_scale, openmbot_slam_state->gyro_bias, openmbot_slam_state->cpu_us_per_s, openmbot_slam_state->sweeps, openmbot_slam_state->closures, openmbot_slam_state->rejected, openmbot_slam_state->ring_drops, openmbot_slam_state->bracket_rejects, openmbot_slam_state->map_generation, openmbot_slam_state->walls, openmbot_slam_state->wall_cycle, openmbot_slam_state->stack_free_bytes, openmbot_slam_state->frame_id, openmbot_slam_state->flags);
}

/**
 * @brief Encode a openmbot_slam_state struct with provided status structure
 *
 * @param system_id ID of this system
 * @param component_id ID of this component (e.g. 200 for IMU)
 * @param status MAVLink status structure
 * @param msg The MAVLink message to compress the data into
 * @param openmbot_slam_state C-struct to read the message contents from
 */
static inline uint16_t mavlink_msg_openmbot_slam_state_encode_status(uint8_t system_id, uint8_t component_id, mavlink_status_t* _status, mavlink_message_t* msg, const mavlink_openmbot_slam_state_t* openmbot_slam_state)
{
    return mavlink_msg_openmbot_slam_state_pack_status(system_id, component_id, _status, msg,  openmbot_slam_state->time_us, openmbot_slam_state->pose_time_us, openmbot_slam_state->x, openmbot_slam_state->y, openmbot_slam_state->yaw, openmbot_slam_state->cov_x, openmbot_slam_state->cov_y, openmbot_slam_state->cov_yaw, openmbot_slam_state->wheel_scale, openmbot_slam_state->gyro_bias, openmbot_slam_state->cpu_us_per_s, openmbot_slam_state->sweeps, openmbot_slam_state->closures, openmbot_slam_state->rejected, openmbot_slam_state->ring_drops, openmbot_slam_state->bracket_rejects, openmbot_slam_state->map_generation, openmbot_slam_state->walls, openmbot_slam_state->wall_cycle, openmbot_slam_state->stack_free_bytes, openmbot_slam_state->frame_id, openmbot_slam_state->flags);
}

/**
 * @brief Send a openmbot_slam_state message
 * @param chan MAVLink channel to send the message
 *
 * @param time_us [us] Device clock (esp_timer) when the worker published this snapshot.
 * @param pose_time_us [us] Device clock of the odometry instant the SLAM pose belongs to (host: map from odom at this time).
 * @param x [m] Corrected position in the map frame (frame_id).
 * @param y [m] Corrected position in the map frame.
 * @param yaw [rad] Corrected yaw in the map frame, counter-clockwise positive, wrapped to +-pi.
 * @param cov_x [m*m] Covariance diagonal of x.
 * @param cov_y [m*m] Covariance diagonal of y.
 * @param cov_yaw [rad*rad] Covariance diagonal of yaw.
 * @param wheel_scale  Estimated wheel scale, 1.0 nominal.
 * @param gyro_bias [rad/s] Estimated gyro yaw bias.
 * @param cpu_us_per_s [us] Wall time the SLAM task spent working in the last second (includes preemption).
 * @param sweeps  Sweeps processed in this generation.
 * @param closures  Loop closures in this generation.
 * @param rejected  Rejected wall updates in this generation.
 * @param ring_drops  Records the producer dropped because the feed ring was full (drop-new), since boot.
 * @param bracket_rejects  Sonar samples rejected for lack of a bracketing pose within 150 ms, since boot.
 * @param map_generation  Map generation, incremented by RESET, a fresh ENABLE and an automatic session reset; wraps, never 0 while enabled.
 * @param walls  Walls in the current generation (the length of the list being broadcast).
 * @param wall_cycle  Sequence number of the wall list snapshot being broadcast as OPENMBOT_SLAM_WALL.
 * @param stack_free_bytes [bytes] Stack high-water mark of the SLAM task (bytes never used).
 * @param frame_id  1 = SLAM map frame of map_generation: origin at the robot position when the generation started, x forward at the start, y left, metres, yaw counter-clockwise.
 * @param flags  bit0 enabled, bit1 sweep active (worker applied the begin), bit2 sweep wanted (advisory request of the planner, nothing moves), bit3 pose valid, bit4 feed ring was full in the last second, bit6 sweep auto-ended at the sample cap (latched until the next begin).
 */
#ifdef MAVLINK_USE_CONVENIENCE_FUNCTIONS

static inline void mavlink_msg_openmbot_slam_state_send(mavlink_channel_t chan, uint64_t time_us, uint64_t pose_time_us, float x, float y, float yaw, float cov_x, float cov_y, float cov_yaw, float wheel_scale, float gyro_bias, uint32_t cpu_us_per_s, uint32_t sweeps, uint32_t closures, uint32_t rejected, uint32_t ring_drops, uint32_t bracket_rejects, uint16_t map_generation, uint16_t walls, uint16_t wall_cycle, uint16_t stack_free_bytes, uint8_t frame_id, uint8_t flags)
{
#if MAVLINK_NEED_BYTE_SWAP || !MAVLINK_ALIGNED_FIELDS
    char buf[MAVLINK_MSG_ID_OPENMBOT_SLAM_STATE_LEN];
    _mav_put_uint64_t(buf, 0, time_us);
    _mav_put_uint64_t(buf, 8, pose_time_us);
    _mav_put_float(buf, 16, x);
    _mav_put_float(buf, 20, y);
    _mav_put_float(buf, 24, yaw);
    _mav_put_float(buf, 28, cov_x);
    _mav_put_float(buf, 32, cov_y);
    _mav_put_float(buf, 36, cov_yaw);
    _mav_put_float(buf, 40, wheel_scale);
    _mav_put_float(buf, 44, gyro_bias);
    _mav_put_uint32_t(buf, 48, cpu_us_per_s);
    _mav_put_uint32_t(buf, 52, sweeps);
    _mav_put_uint32_t(buf, 56, closures);
    _mav_put_uint32_t(buf, 60, rejected);
    _mav_put_uint32_t(buf, 64, ring_drops);
    _mav_put_uint32_t(buf, 68, bracket_rejects);
    _mav_put_uint16_t(buf, 72, map_generation);
    _mav_put_uint16_t(buf, 74, walls);
    _mav_put_uint16_t(buf, 76, wall_cycle);
    _mav_put_uint16_t(buf, 78, stack_free_bytes);
    _mav_put_uint8_t(buf, 80, frame_id);
    _mav_put_uint8_t(buf, 81, flags);

    _mav_finalize_message_chan_send(chan, MAVLINK_MSG_ID_OPENMBOT_SLAM_STATE, buf, MAVLINK_MSG_ID_OPENMBOT_SLAM_STATE_MIN_LEN, MAVLINK_MSG_ID_OPENMBOT_SLAM_STATE_LEN, MAVLINK_MSG_ID_OPENMBOT_SLAM_STATE_CRC);
#else
    mavlink_openmbot_slam_state_t packet;
    packet.time_us = time_us;
    packet.pose_time_us = pose_time_us;
    packet.x = x;
    packet.y = y;
    packet.yaw = yaw;
    packet.cov_x = cov_x;
    packet.cov_y = cov_y;
    packet.cov_yaw = cov_yaw;
    packet.wheel_scale = wheel_scale;
    packet.gyro_bias = gyro_bias;
    packet.cpu_us_per_s = cpu_us_per_s;
    packet.sweeps = sweeps;
    packet.closures = closures;
    packet.rejected = rejected;
    packet.ring_drops = ring_drops;
    packet.bracket_rejects = bracket_rejects;
    packet.map_generation = map_generation;
    packet.walls = walls;
    packet.wall_cycle = wall_cycle;
    packet.stack_free_bytes = stack_free_bytes;
    packet.frame_id = frame_id;
    packet.flags = flags;

    _mav_finalize_message_chan_send(chan, MAVLINK_MSG_ID_OPENMBOT_SLAM_STATE, (const char *)&packet, MAVLINK_MSG_ID_OPENMBOT_SLAM_STATE_MIN_LEN, MAVLINK_MSG_ID_OPENMBOT_SLAM_STATE_LEN, MAVLINK_MSG_ID_OPENMBOT_SLAM_STATE_CRC);
#endif
}

/**
 * @brief Send a openmbot_slam_state message
 * @param chan MAVLink channel to send the message
 * @param struct The MAVLink struct to serialize
 */
static inline void mavlink_msg_openmbot_slam_state_send_struct(mavlink_channel_t chan, const mavlink_openmbot_slam_state_t* openmbot_slam_state)
{
#if MAVLINK_NEED_BYTE_SWAP || !MAVLINK_ALIGNED_FIELDS
    mavlink_msg_openmbot_slam_state_send(chan, openmbot_slam_state->time_us, openmbot_slam_state->pose_time_us, openmbot_slam_state->x, openmbot_slam_state->y, openmbot_slam_state->yaw, openmbot_slam_state->cov_x, openmbot_slam_state->cov_y, openmbot_slam_state->cov_yaw, openmbot_slam_state->wheel_scale, openmbot_slam_state->gyro_bias, openmbot_slam_state->cpu_us_per_s, openmbot_slam_state->sweeps, openmbot_slam_state->closures, openmbot_slam_state->rejected, openmbot_slam_state->ring_drops, openmbot_slam_state->bracket_rejects, openmbot_slam_state->map_generation, openmbot_slam_state->walls, openmbot_slam_state->wall_cycle, openmbot_slam_state->stack_free_bytes, openmbot_slam_state->frame_id, openmbot_slam_state->flags);
#else
    _mav_finalize_message_chan_send(chan, MAVLINK_MSG_ID_OPENMBOT_SLAM_STATE, (const char *)openmbot_slam_state, MAVLINK_MSG_ID_OPENMBOT_SLAM_STATE_MIN_LEN, MAVLINK_MSG_ID_OPENMBOT_SLAM_STATE_LEN, MAVLINK_MSG_ID_OPENMBOT_SLAM_STATE_CRC);
#endif
}

#if MAVLINK_MSG_ID_OPENMBOT_SLAM_STATE_LEN <= MAVLINK_MAX_PAYLOAD_LEN
/*
  This variant of _send() can be used to save stack space by reusing
  memory from the receive buffer.  The caller provides a
  mavlink_message_t which is the size of a full mavlink message. This
  is usually the receive buffer for the channel, and allows a reply to an
  incoming message with minimum stack space usage.
 */
static inline void mavlink_msg_openmbot_slam_state_send_buf(mavlink_message_t *msgbuf, mavlink_channel_t chan,  uint64_t time_us, uint64_t pose_time_us, float x, float y, float yaw, float cov_x, float cov_y, float cov_yaw, float wheel_scale, float gyro_bias, uint32_t cpu_us_per_s, uint32_t sweeps, uint32_t closures, uint32_t rejected, uint32_t ring_drops, uint32_t bracket_rejects, uint16_t map_generation, uint16_t walls, uint16_t wall_cycle, uint16_t stack_free_bytes, uint8_t frame_id, uint8_t flags)
{
#if MAVLINK_NEED_BYTE_SWAP || !MAVLINK_ALIGNED_FIELDS
    char *buf = (char *)msgbuf;
    _mav_put_uint64_t(buf, 0, time_us);
    _mav_put_uint64_t(buf, 8, pose_time_us);
    _mav_put_float(buf, 16, x);
    _mav_put_float(buf, 20, y);
    _mav_put_float(buf, 24, yaw);
    _mav_put_float(buf, 28, cov_x);
    _mav_put_float(buf, 32, cov_y);
    _mav_put_float(buf, 36, cov_yaw);
    _mav_put_float(buf, 40, wheel_scale);
    _mav_put_float(buf, 44, gyro_bias);
    _mav_put_uint32_t(buf, 48, cpu_us_per_s);
    _mav_put_uint32_t(buf, 52, sweeps);
    _mav_put_uint32_t(buf, 56, closures);
    _mav_put_uint32_t(buf, 60, rejected);
    _mav_put_uint32_t(buf, 64, ring_drops);
    _mav_put_uint32_t(buf, 68, bracket_rejects);
    _mav_put_uint16_t(buf, 72, map_generation);
    _mav_put_uint16_t(buf, 74, walls);
    _mav_put_uint16_t(buf, 76, wall_cycle);
    _mav_put_uint16_t(buf, 78, stack_free_bytes);
    _mav_put_uint8_t(buf, 80, frame_id);
    _mav_put_uint8_t(buf, 81, flags);

    _mav_finalize_message_chan_send(chan, MAVLINK_MSG_ID_OPENMBOT_SLAM_STATE, buf, MAVLINK_MSG_ID_OPENMBOT_SLAM_STATE_MIN_LEN, MAVLINK_MSG_ID_OPENMBOT_SLAM_STATE_LEN, MAVLINK_MSG_ID_OPENMBOT_SLAM_STATE_CRC);
#else
    mavlink_openmbot_slam_state_t *packet = (mavlink_openmbot_slam_state_t *)msgbuf;
    packet->time_us = time_us;
    packet->pose_time_us = pose_time_us;
    packet->x = x;
    packet->y = y;
    packet->yaw = yaw;
    packet->cov_x = cov_x;
    packet->cov_y = cov_y;
    packet->cov_yaw = cov_yaw;
    packet->wheel_scale = wheel_scale;
    packet->gyro_bias = gyro_bias;
    packet->cpu_us_per_s = cpu_us_per_s;
    packet->sweeps = sweeps;
    packet->closures = closures;
    packet->rejected = rejected;
    packet->ring_drops = ring_drops;
    packet->bracket_rejects = bracket_rejects;
    packet->map_generation = map_generation;
    packet->walls = walls;
    packet->wall_cycle = wall_cycle;
    packet->stack_free_bytes = stack_free_bytes;
    packet->frame_id = frame_id;
    packet->flags = flags;

    _mav_finalize_message_chan_send(chan, MAVLINK_MSG_ID_OPENMBOT_SLAM_STATE, (const char *)packet, MAVLINK_MSG_ID_OPENMBOT_SLAM_STATE_MIN_LEN, MAVLINK_MSG_ID_OPENMBOT_SLAM_STATE_LEN, MAVLINK_MSG_ID_OPENMBOT_SLAM_STATE_CRC);
#endif
}
#endif

#endif

// MESSAGE OPENMBOT_SLAM_STATE UNPACKING


/**
 * @brief Get field time_us from openmbot_slam_state message
 *
 * @return [us] Device clock (esp_timer) when the worker published this snapshot.
 */
static inline uint64_t mavlink_msg_openmbot_slam_state_get_time_us(const mavlink_message_t* msg)
{
    return _MAV_RETURN_uint64_t(msg,  0);
}

/**
 * @brief Get field pose_time_us from openmbot_slam_state message
 *
 * @return [us] Device clock of the odometry instant the SLAM pose belongs to (host: map from odom at this time).
 */
static inline uint64_t mavlink_msg_openmbot_slam_state_get_pose_time_us(const mavlink_message_t* msg)
{
    return _MAV_RETURN_uint64_t(msg,  8);
}

/**
 * @brief Get field x from openmbot_slam_state message
 *
 * @return [m] Corrected position in the map frame (frame_id).
 */
static inline float mavlink_msg_openmbot_slam_state_get_x(const mavlink_message_t* msg)
{
    return _MAV_RETURN_float(msg,  16);
}

/**
 * @brief Get field y from openmbot_slam_state message
 *
 * @return [m] Corrected position in the map frame.
 */
static inline float mavlink_msg_openmbot_slam_state_get_y(const mavlink_message_t* msg)
{
    return _MAV_RETURN_float(msg,  20);
}

/**
 * @brief Get field yaw from openmbot_slam_state message
 *
 * @return [rad] Corrected yaw in the map frame, counter-clockwise positive, wrapped to +-pi.
 */
static inline float mavlink_msg_openmbot_slam_state_get_yaw(const mavlink_message_t* msg)
{
    return _MAV_RETURN_float(msg,  24);
}

/**
 * @brief Get field cov_x from openmbot_slam_state message
 *
 * @return [m*m] Covariance diagonal of x.
 */
static inline float mavlink_msg_openmbot_slam_state_get_cov_x(const mavlink_message_t* msg)
{
    return _MAV_RETURN_float(msg,  28);
}

/**
 * @brief Get field cov_y from openmbot_slam_state message
 *
 * @return [m*m] Covariance diagonal of y.
 */
static inline float mavlink_msg_openmbot_slam_state_get_cov_y(const mavlink_message_t* msg)
{
    return _MAV_RETURN_float(msg,  32);
}

/**
 * @brief Get field cov_yaw from openmbot_slam_state message
 *
 * @return [rad*rad] Covariance diagonal of yaw.
 */
static inline float mavlink_msg_openmbot_slam_state_get_cov_yaw(const mavlink_message_t* msg)
{
    return _MAV_RETURN_float(msg,  36);
}

/**
 * @brief Get field wheel_scale from openmbot_slam_state message
 *
 * @return  Estimated wheel scale, 1.0 nominal.
 */
static inline float mavlink_msg_openmbot_slam_state_get_wheel_scale(const mavlink_message_t* msg)
{
    return _MAV_RETURN_float(msg,  40);
}

/**
 * @brief Get field gyro_bias from openmbot_slam_state message
 *
 * @return [rad/s] Estimated gyro yaw bias.
 */
static inline float mavlink_msg_openmbot_slam_state_get_gyro_bias(const mavlink_message_t* msg)
{
    return _MAV_RETURN_float(msg,  44);
}

/**
 * @brief Get field cpu_us_per_s from openmbot_slam_state message
 *
 * @return [us] Wall time the SLAM task spent working in the last second (includes preemption).
 */
static inline uint32_t mavlink_msg_openmbot_slam_state_get_cpu_us_per_s(const mavlink_message_t* msg)
{
    return _MAV_RETURN_uint32_t(msg,  48);
}

/**
 * @brief Get field sweeps from openmbot_slam_state message
 *
 * @return  Sweeps processed in this generation.
 */
static inline uint32_t mavlink_msg_openmbot_slam_state_get_sweeps(const mavlink_message_t* msg)
{
    return _MAV_RETURN_uint32_t(msg,  52);
}

/**
 * @brief Get field closures from openmbot_slam_state message
 *
 * @return  Loop closures in this generation.
 */
static inline uint32_t mavlink_msg_openmbot_slam_state_get_closures(const mavlink_message_t* msg)
{
    return _MAV_RETURN_uint32_t(msg,  56);
}

/**
 * @brief Get field rejected from openmbot_slam_state message
 *
 * @return  Rejected wall updates in this generation.
 */
static inline uint32_t mavlink_msg_openmbot_slam_state_get_rejected(const mavlink_message_t* msg)
{
    return _MAV_RETURN_uint32_t(msg,  60);
}

/**
 * @brief Get field ring_drops from openmbot_slam_state message
 *
 * @return  Records the producer dropped because the feed ring was full (drop-new), since boot.
 */
static inline uint32_t mavlink_msg_openmbot_slam_state_get_ring_drops(const mavlink_message_t* msg)
{
    return _MAV_RETURN_uint32_t(msg,  64);
}

/**
 * @brief Get field bracket_rejects from openmbot_slam_state message
 *
 * @return  Sonar samples rejected for lack of a bracketing pose within 150 ms, since boot.
 */
static inline uint32_t mavlink_msg_openmbot_slam_state_get_bracket_rejects(const mavlink_message_t* msg)
{
    return _MAV_RETURN_uint32_t(msg,  68);
}

/**
 * @brief Get field map_generation from openmbot_slam_state message
 *
 * @return  Map generation, incremented by RESET, a fresh ENABLE and an automatic session reset; wraps, never 0 while enabled.
 */
static inline uint16_t mavlink_msg_openmbot_slam_state_get_map_generation(const mavlink_message_t* msg)
{
    return _MAV_RETURN_uint16_t(msg,  72);
}

/**
 * @brief Get field walls from openmbot_slam_state message
 *
 * @return  Walls in the current generation (the length of the list being broadcast).
 */
static inline uint16_t mavlink_msg_openmbot_slam_state_get_walls(const mavlink_message_t* msg)
{
    return _MAV_RETURN_uint16_t(msg,  74);
}

/**
 * @brief Get field wall_cycle from openmbot_slam_state message
 *
 * @return  Sequence number of the wall list snapshot being broadcast as OPENMBOT_SLAM_WALL.
 */
static inline uint16_t mavlink_msg_openmbot_slam_state_get_wall_cycle(const mavlink_message_t* msg)
{
    return _MAV_RETURN_uint16_t(msg,  76);
}

/**
 * @brief Get field stack_free_bytes from openmbot_slam_state message
 *
 * @return [bytes] Stack high-water mark of the SLAM task (bytes never used).
 */
static inline uint16_t mavlink_msg_openmbot_slam_state_get_stack_free_bytes(const mavlink_message_t* msg)
{
    return _MAV_RETURN_uint16_t(msg,  78);
}

/**
 * @brief Get field frame_id from openmbot_slam_state message
 *
 * @return  1 = SLAM map frame of map_generation: origin at the robot position when the generation started, x forward at the start, y left, metres, yaw counter-clockwise.
 */
static inline uint8_t mavlink_msg_openmbot_slam_state_get_frame_id(const mavlink_message_t* msg)
{
    return _MAV_RETURN_uint8_t(msg,  80);
}

/**
 * @brief Get field flags from openmbot_slam_state message
 *
 * @return  bit0 enabled, bit1 sweep active (worker applied the begin), bit2 sweep wanted (advisory request of the planner, nothing moves), bit3 pose valid, bit4 feed ring was full in the last second, bit6 sweep auto-ended at the sample cap (latched until the next begin).
 */
static inline uint8_t mavlink_msg_openmbot_slam_state_get_flags(const mavlink_message_t* msg)
{
    return _MAV_RETURN_uint8_t(msg,  81);
}

/**
 * @brief Decode a openmbot_slam_state message into a struct
 *
 * @param msg The message to decode
 * @param openmbot_slam_state C-struct to decode the message contents into
 */
static inline void mavlink_msg_openmbot_slam_state_decode(const mavlink_message_t* msg, mavlink_openmbot_slam_state_t* openmbot_slam_state)
{
#if MAVLINK_NEED_BYTE_SWAP || !MAVLINK_ALIGNED_FIELDS
    openmbot_slam_state->time_us = mavlink_msg_openmbot_slam_state_get_time_us(msg);
    openmbot_slam_state->pose_time_us = mavlink_msg_openmbot_slam_state_get_pose_time_us(msg);
    openmbot_slam_state->x = mavlink_msg_openmbot_slam_state_get_x(msg);
    openmbot_slam_state->y = mavlink_msg_openmbot_slam_state_get_y(msg);
    openmbot_slam_state->yaw = mavlink_msg_openmbot_slam_state_get_yaw(msg);
    openmbot_slam_state->cov_x = mavlink_msg_openmbot_slam_state_get_cov_x(msg);
    openmbot_slam_state->cov_y = mavlink_msg_openmbot_slam_state_get_cov_y(msg);
    openmbot_slam_state->cov_yaw = mavlink_msg_openmbot_slam_state_get_cov_yaw(msg);
    openmbot_slam_state->wheel_scale = mavlink_msg_openmbot_slam_state_get_wheel_scale(msg);
    openmbot_slam_state->gyro_bias = mavlink_msg_openmbot_slam_state_get_gyro_bias(msg);
    openmbot_slam_state->cpu_us_per_s = mavlink_msg_openmbot_slam_state_get_cpu_us_per_s(msg);
    openmbot_slam_state->sweeps = mavlink_msg_openmbot_slam_state_get_sweeps(msg);
    openmbot_slam_state->closures = mavlink_msg_openmbot_slam_state_get_closures(msg);
    openmbot_slam_state->rejected = mavlink_msg_openmbot_slam_state_get_rejected(msg);
    openmbot_slam_state->ring_drops = mavlink_msg_openmbot_slam_state_get_ring_drops(msg);
    openmbot_slam_state->bracket_rejects = mavlink_msg_openmbot_slam_state_get_bracket_rejects(msg);
    openmbot_slam_state->map_generation = mavlink_msg_openmbot_slam_state_get_map_generation(msg);
    openmbot_slam_state->walls = mavlink_msg_openmbot_slam_state_get_walls(msg);
    openmbot_slam_state->wall_cycle = mavlink_msg_openmbot_slam_state_get_wall_cycle(msg);
    openmbot_slam_state->stack_free_bytes = mavlink_msg_openmbot_slam_state_get_stack_free_bytes(msg);
    openmbot_slam_state->frame_id = mavlink_msg_openmbot_slam_state_get_frame_id(msg);
    openmbot_slam_state->flags = mavlink_msg_openmbot_slam_state_get_flags(msg);
#else
        uint8_t len = msg->len < MAVLINK_MSG_ID_OPENMBOT_SLAM_STATE_LEN? msg->len : MAVLINK_MSG_ID_OPENMBOT_SLAM_STATE_LEN;
        memset(openmbot_slam_state, 0, MAVLINK_MSG_ID_OPENMBOT_SLAM_STATE_LEN);
    memcpy(openmbot_slam_state, _MAV_PAYLOAD(msg), len);
#endif
}
