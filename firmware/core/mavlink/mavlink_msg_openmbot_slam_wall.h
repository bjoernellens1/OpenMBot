#pragma once
// MESSAGE OPENMBOT_SLAM_WALL PACKING

#include <stdint.h>

#define MAVLINK_MSG_ID_OPENMBOT_SLAM_WALL 42261


typedef struct __mavlink_openmbot_slam_wall_t {
 uint64_t time_us; /*< [us] Device clock when this cycle's wall snapshot was taken.*/
 uint64_t last_obs_us; /*< [us] Device clock when the worker last saw this wall's observation count grow (creation time if new).*/
 float x0; /*< [m] Segment start x in the map frame.*/
 float y0; /*< [m] Segment start y.*/
 float x1; /*< [m] Segment end x.*/
 float y1; /*< [m] Segment end y.*/
 uint16_t obs; /*<  Observation count (confidence).*/
 uint16_t map_generation; /*<  Map generation of this wall list.*/
 uint16_t cycle; /*<  wall_cycle of the state message this list belongs to.*/
 uint8_t wall_index; /*<  Index within the cycle, 0..wall_count-1.*/
 uint8_t wall_count; /*<  Walls in this cycle.*/
 uint8_t k; /*<  Wall normal = k * 90 degrees (0..3).*/
 uint8_t frame_id; /*<  Map frame id, as in OPENMBOT_SLAM_STATE.*/
} mavlink_openmbot_slam_wall_t;

#define MAVLINK_MSG_ID_OPENMBOT_SLAM_WALL_LEN 42
#define MAVLINK_MSG_ID_OPENMBOT_SLAM_WALL_MIN_LEN 42
#define MAVLINK_MSG_ID_42261_LEN 42
#define MAVLINK_MSG_ID_42261_MIN_LEN 42

#define MAVLINK_MSG_ID_OPENMBOT_SLAM_WALL_CRC 151
#define MAVLINK_MSG_ID_42261_CRC 151



#if MAVLINK_COMMAND_24BIT
#define MAVLINK_MESSAGE_INFO_OPENMBOT_SLAM_WALL { \
    42261, \
    "OPENMBOT_SLAM_WALL", \
    13, \
    {  { "time_us", NULL, MAVLINK_TYPE_UINT64_T, 0, 0, offsetof(mavlink_openmbot_slam_wall_t, time_us) }, \
         { "last_obs_us", NULL, MAVLINK_TYPE_UINT64_T, 0, 8, offsetof(mavlink_openmbot_slam_wall_t, last_obs_us) }, \
         { "x0", NULL, MAVLINK_TYPE_FLOAT, 0, 16, offsetof(mavlink_openmbot_slam_wall_t, x0) }, \
         { "y0", NULL, MAVLINK_TYPE_FLOAT, 0, 20, offsetof(mavlink_openmbot_slam_wall_t, y0) }, \
         { "x1", NULL, MAVLINK_TYPE_FLOAT, 0, 24, offsetof(mavlink_openmbot_slam_wall_t, x1) }, \
         { "y1", NULL, MAVLINK_TYPE_FLOAT, 0, 28, offsetof(mavlink_openmbot_slam_wall_t, y1) }, \
         { "obs", NULL, MAVLINK_TYPE_UINT16_T, 0, 32, offsetof(mavlink_openmbot_slam_wall_t, obs) }, \
         { "map_generation", NULL, MAVLINK_TYPE_UINT16_T, 0, 34, offsetof(mavlink_openmbot_slam_wall_t, map_generation) }, \
         { "cycle", NULL, MAVLINK_TYPE_UINT16_T, 0, 36, offsetof(mavlink_openmbot_slam_wall_t, cycle) }, \
         { "wall_index", NULL, MAVLINK_TYPE_UINT8_T, 0, 38, offsetof(mavlink_openmbot_slam_wall_t, wall_index) }, \
         { "wall_count", NULL, MAVLINK_TYPE_UINT8_T, 0, 39, offsetof(mavlink_openmbot_slam_wall_t, wall_count) }, \
         { "k", NULL, MAVLINK_TYPE_UINT8_T, 0, 40, offsetof(mavlink_openmbot_slam_wall_t, k) }, \
         { "frame_id", NULL, MAVLINK_TYPE_UINT8_T, 0, 41, offsetof(mavlink_openmbot_slam_wall_t, frame_id) }, \
         } \
}
#else
#define MAVLINK_MESSAGE_INFO_OPENMBOT_SLAM_WALL { \
    "OPENMBOT_SLAM_WALL", \
    13, \
    {  { "time_us", NULL, MAVLINK_TYPE_UINT64_T, 0, 0, offsetof(mavlink_openmbot_slam_wall_t, time_us) }, \
         { "last_obs_us", NULL, MAVLINK_TYPE_UINT64_T, 0, 8, offsetof(mavlink_openmbot_slam_wall_t, last_obs_us) }, \
         { "x0", NULL, MAVLINK_TYPE_FLOAT, 0, 16, offsetof(mavlink_openmbot_slam_wall_t, x0) }, \
         { "y0", NULL, MAVLINK_TYPE_FLOAT, 0, 20, offsetof(mavlink_openmbot_slam_wall_t, y0) }, \
         { "x1", NULL, MAVLINK_TYPE_FLOAT, 0, 24, offsetof(mavlink_openmbot_slam_wall_t, x1) }, \
         { "y1", NULL, MAVLINK_TYPE_FLOAT, 0, 28, offsetof(mavlink_openmbot_slam_wall_t, y1) }, \
         { "obs", NULL, MAVLINK_TYPE_UINT16_T, 0, 32, offsetof(mavlink_openmbot_slam_wall_t, obs) }, \
         { "map_generation", NULL, MAVLINK_TYPE_UINT16_T, 0, 34, offsetof(mavlink_openmbot_slam_wall_t, map_generation) }, \
         { "cycle", NULL, MAVLINK_TYPE_UINT16_T, 0, 36, offsetof(mavlink_openmbot_slam_wall_t, cycle) }, \
         { "wall_index", NULL, MAVLINK_TYPE_UINT8_T, 0, 38, offsetof(mavlink_openmbot_slam_wall_t, wall_index) }, \
         { "wall_count", NULL, MAVLINK_TYPE_UINT8_T, 0, 39, offsetof(mavlink_openmbot_slam_wall_t, wall_count) }, \
         { "k", NULL, MAVLINK_TYPE_UINT8_T, 0, 40, offsetof(mavlink_openmbot_slam_wall_t, k) }, \
         { "frame_id", NULL, MAVLINK_TYPE_UINT8_T, 0, 41, offsetof(mavlink_openmbot_slam_wall_t, frame_id) }, \
         } \
}
#endif

/**
 * @brief Pack a openmbot_slam_wall message
 * @param system_id ID of this system
 * @param component_id ID of this component (e.g. 200 for IMU)
 * @param msg The MAVLink message to compress the data into
 *
 * @param time_us [us] Device clock when this cycle's wall snapshot was taken.
 * @param last_obs_us [us] Device clock when the worker last saw this wall's observation count grow (creation time if new).
 * @param x0 [m] Segment start x in the map frame.
 * @param y0 [m] Segment start y.
 * @param x1 [m] Segment end x.
 * @param y1 [m] Segment end y.
 * @param obs  Observation count (confidence).
 * @param map_generation  Map generation of this wall list.
 * @param cycle  wall_cycle of the state message this list belongs to.
 * @param wall_index  Index within the cycle, 0..wall_count-1.
 * @param wall_count  Walls in this cycle.
 * @param k  Wall normal = k * 90 degrees (0..3).
 * @param frame_id  Map frame id, as in OPENMBOT_SLAM_STATE.
 * @return length of the message in bytes (excluding serial stream start sign)
 */
static inline uint16_t mavlink_msg_openmbot_slam_wall_pack(uint8_t system_id, uint8_t component_id, mavlink_message_t* msg,
                               uint64_t time_us, uint64_t last_obs_us, float x0, float y0, float x1, float y1, uint16_t obs, uint16_t map_generation, uint16_t cycle, uint8_t wall_index, uint8_t wall_count, uint8_t k, uint8_t frame_id)
{
#if MAVLINK_NEED_BYTE_SWAP || !MAVLINK_ALIGNED_FIELDS
    char buf[MAVLINK_MSG_ID_OPENMBOT_SLAM_WALL_LEN];
    _mav_put_uint64_t(buf, 0, time_us);
    _mav_put_uint64_t(buf, 8, last_obs_us);
    _mav_put_float(buf, 16, x0);
    _mav_put_float(buf, 20, y0);
    _mav_put_float(buf, 24, x1);
    _mav_put_float(buf, 28, y1);
    _mav_put_uint16_t(buf, 32, obs);
    _mav_put_uint16_t(buf, 34, map_generation);
    _mav_put_uint16_t(buf, 36, cycle);
    _mav_put_uint8_t(buf, 38, wall_index);
    _mav_put_uint8_t(buf, 39, wall_count);
    _mav_put_uint8_t(buf, 40, k);
    _mav_put_uint8_t(buf, 41, frame_id);

        memcpy(_MAV_PAYLOAD_NON_CONST(msg), buf, MAVLINK_MSG_ID_OPENMBOT_SLAM_WALL_LEN);
#else
    mavlink_openmbot_slam_wall_t packet;
    packet.time_us = time_us;
    packet.last_obs_us = last_obs_us;
    packet.x0 = x0;
    packet.y0 = y0;
    packet.x1 = x1;
    packet.y1 = y1;
    packet.obs = obs;
    packet.map_generation = map_generation;
    packet.cycle = cycle;
    packet.wall_index = wall_index;
    packet.wall_count = wall_count;
    packet.k = k;
    packet.frame_id = frame_id;

        memcpy(_MAV_PAYLOAD_NON_CONST(msg), &packet, MAVLINK_MSG_ID_OPENMBOT_SLAM_WALL_LEN);
#endif

    msg->msgid = MAVLINK_MSG_ID_OPENMBOT_SLAM_WALL;
    return mavlink_finalize_message(msg, system_id, component_id, MAVLINK_MSG_ID_OPENMBOT_SLAM_WALL_MIN_LEN, MAVLINK_MSG_ID_OPENMBOT_SLAM_WALL_LEN, MAVLINK_MSG_ID_OPENMBOT_SLAM_WALL_CRC);
}

/**
 * @brief Pack a openmbot_slam_wall message
 * @param system_id ID of this system
 * @param component_id ID of this component (e.g. 200 for IMU)
 * @param status MAVLink status structure
 * @param msg The MAVLink message to compress the data into
 *
 * @param time_us [us] Device clock when this cycle's wall snapshot was taken.
 * @param last_obs_us [us] Device clock when the worker last saw this wall's observation count grow (creation time if new).
 * @param x0 [m] Segment start x in the map frame.
 * @param y0 [m] Segment start y.
 * @param x1 [m] Segment end x.
 * @param y1 [m] Segment end y.
 * @param obs  Observation count (confidence).
 * @param map_generation  Map generation of this wall list.
 * @param cycle  wall_cycle of the state message this list belongs to.
 * @param wall_index  Index within the cycle, 0..wall_count-1.
 * @param wall_count  Walls in this cycle.
 * @param k  Wall normal = k * 90 degrees (0..3).
 * @param frame_id  Map frame id, as in OPENMBOT_SLAM_STATE.
 * @return length of the message in bytes (excluding serial stream start sign)
 */
static inline uint16_t mavlink_msg_openmbot_slam_wall_pack_status(uint8_t system_id, uint8_t component_id, mavlink_status_t *_status, mavlink_message_t* msg,
                               uint64_t time_us, uint64_t last_obs_us, float x0, float y0, float x1, float y1, uint16_t obs, uint16_t map_generation, uint16_t cycle, uint8_t wall_index, uint8_t wall_count, uint8_t k, uint8_t frame_id)
{
#if MAVLINK_NEED_BYTE_SWAP || !MAVLINK_ALIGNED_FIELDS
    char buf[MAVLINK_MSG_ID_OPENMBOT_SLAM_WALL_LEN];
    _mav_put_uint64_t(buf, 0, time_us);
    _mav_put_uint64_t(buf, 8, last_obs_us);
    _mav_put_float(buf, 16, x0);
    _mav_put_float(buf, 20, y0);
    _mav_put_float(buf, 24, x1);
    _mav_put_float(buf, 28, y1);
    _mav_put_uint16_t(buf, 32, obs);
    _mav_put_uint16_t(buf, 34, map_generation);
    _mav_put_uint16_t(buf, 36, cycle);
    _mav_put_uint8_t(buf, 38, wall_index);
    _mav_put_uint8_t(buf, 39, wall_count);
    _mav_put_uint8_t(buf, 40, k);
    _mav_put_uint8_t(buf, 41, frame_id);

        memcpy(_MAV_PAYLOAD_NON_CONST(msg), buf, MAVLINK_MSG_ID_OPENMBOT_SLAM_WALL_LEN);
#else
    mavlink_openmbot_slam_wall_t packet;
    packet.time_us = time_us;
    packet.last_obs_us = last_obs_us;
    packet.x0 = x0;
    packet.y0 = y0;
    packet.x1 = x1;
    packet.y1 = y1;
    packet.obs = obs;
    packet.map_generation = map_generation;
    packet.cycle = cycle;
    packet.wall_index = wall_index;
    packet.wall_count = wall_count;
    packet.k = k;
    packet.frame_id = frame_id;

        memcpy(_MAV_PAYLOAD_NON_CONST(msg), &packet, MAVLINK_MSG_ID_OPENMBOT_SLAM_WALL_LEN);
#endif

    msg->msgid = MAVLINK_MSG_ID_OPENMBOT_SLAM_WALL;
#if MAVLINK_CRC_EXTRA
    return mavlink_finalize_message_buffer(msg, system_id, component_id, _status, MAVLINK_MSG_ID_OPENMBOT_SLAM_WALL_MIN_LEN, MAVLINK_MSG_ID_OPENMBOT_SLAM_WALL_LEN, MAVLINK_MSG_ID_OPENMBOT_SLAM_WALL_CRC);
#else
    return mavlink_finalize_message_buffer(msg, system_id, component_id, _status, MAVLINK_MSG_ID_OPENMBOT_SLAM_WALL_MIN_LEN, MAVLINK_MSG_ID_OPENMBOT_SLAM_WALL_LEN);
#endif
}

/**
 * @brief Pack a openmbot_slam_wall message on a channel
 * @param system_id ID of this system
 * @param component_id ID of this component (e.g. 200 for IMU)
 * @param chan The MAVLink channel this message will be sent over
 * @param msg The MAVLink message to compress the data into
 * @param time_us [us] Device clock when this cycle's wall snapshot was taken.
 * @param last_obs_us [us] Device clock when the worker last saw this wall's observation count grow (creation time if new).
 * @param x0 [m] Segment start x in the map frame.
 * @param y0 [m] Segment start y.
 * @param x1 [m] Segment end x.
 * @param y1 [m] Segment end y.
 * @param obs  Observation count (confidence).
 * @param map_generation  Map generation of this wall list.
 * @param cycle  wall_cycle of the state message this list belongs to.
 * @param wall_index  Index within the cycle, 0..wall_count-1.
 * @param wall_count  Walls in this cycle.
 * @param k  Wall normal = k * 90 degrees (0..3).
 * @param frame_id  Map frame id, as in OPENMBOT_SLAM_STATE.
 * @return length of the message in bytes (excluding serial stream start sign)
 */
static inline uint16_t mavlink_msg_openmbot_slam_wall_pack_chan(uint8_t system_id, uint8_t component_id, uint8_t chan,
                               mavlink_message_t* msg,
                                   uint64_t time_us,uint64_t last_obs_us,float x0,float y0,float x1,float y1,uint16_t obs,uint16_t map_generation,uint16_t cycle,uint8_t wall_index,uint8_t wall_count,uint8_t k,uint8_t frame_id)
{
#if MAVLINK_NEED_BYTE_SWAP || !MAVLINK_ALIGNED_FIELDS
    char buf[MAVLINK_MSG_ID_OPENMBOT_SLAM_WALL_LEN];
    _mav_put_uint64_t(buf, 0, time_us);
    _mav_put_uint64_t(buf, 8, last_obs_us);
    _mav_put_float(buf, 16, x0);
    _mav_put_float(buf, 20, y0);
    _mav_put_float(buf, 24, x1);
    _mav_put_float(buf, 28, y1);
    _mav_put_uint16_t(buf, 32, obs);
    _mav_put_uint16_t(buf, 34, map_generation);
    _mav_put_uint16_t(buf, 36, cycle);
    _mav_put_uint8_t(buf, 38, wall_index);
    _mav_put_uint8_t(buf, 39, wall_count);
    _mav_put_uint8_t(buf, 40, k);
    _mav_put_uint8_t(buf, 41, frame_id);

        memcpy(_MAV_PAYLOAD_NON_CONST(msg), buf, MAVLINK_MSG_ID_OPENMBOT_SLAM_WALL_LEN);
#else
    mavlink_openmbot_slam_wall_t packet;
    packet.time_us = time_us;
    packet.last_obs_us = last_obs_us;
    packet.x0 = x0;
    packet.y0 = y0;
    packet.x1 = x1;
    packet.y1 = y1;
    packet.obs = obs;
    packet.map_generation = map_generation;
    packet.cycle = cycle;
    packet.wall_index = wall_index;
    packet.wall_count = wall_count;
    packet.k = k;
    packet.frame_id = frame_id;

        memcpy(_MAV_PAYLOAD_NON_CONST(msg), &packet, MAVLINK_MSG_ID_OPENMBOT_SLAM_WALL_LEN);
#endif

    msg->msgid = MAVLINK_MSG_ID_OPENMBOT_SLAM_WALL;
    return mavlink_finalize_message_chan(msg, system_id, component_id, chan, MAVLINK_MSG_ID_OPENMBOT_SLAM_WALL_MIN_LEN, MAVLINK_MSG_ID_OPENMBOT_SLAM_WALL_LEN, MAVLINK_MSG_ID_OPENMBOT_SLAM_WALL_CRC);
}

/**
 * @brief Encode a openmbot_slam_wall struct
 *
 * @param system_id ID of this system
 * @param component_id ID of this component (e.g. 200 for IMU)
 * @param msg The MAVLink message to compress the data into
 * @param openmbot_slam_wall C-struct to read the message contents from
 */
static inline uint16_t mavlink_msg_openmbot_slam_wall_encode(uint8_t system_id, uint8_t component_id, mavlink_message_t* msg, const mavlink_openmbot_slam_wall_t* openmbot_slam_wall)
{
    return mavlink_msg_openmbot_slam_wall_pack(system_id, component_id, msg, openmbot_slam_wall->time_us, openmbot_slam_wall->last_obs_us, openmbot_slam_wall->x0, openmbot_slam_wall->y0, openmbot_slam_wall->x1, openmbot_slam_wall->y1, openmbot_slam_wall->obs, openmbot_slam_wall->map_generation, openmbot_slam_wall->cycle, openmbot_slam_wall->wall_index, openmbot_slam_wall->wall_count, openmbot_slam_wall->k, openmbot_slam_wall->frame_id);
}

/**
 * @brief Encode a openmbot_slam_wall struct on a channel
 *
 * @param system_id ID of this system
 * @param component_id ID of this component (e.g. 200 for IMU)
 * @param chan The MAVLink channel this message will be sent over
 * @param msg The MAVLink message to compress the data into
 * @param openmbot_slam_wall C-struct to read the message contents from
 */
static inline uint16_t mavlink_msg_openmbot_slam_wall_encode_chan(uint8_t system_id, uint8_t component_id, uint8_t chan, mavlink_message_t* msg, const mavlink_openmbot_slam_wall_t* openmbot_slam_wall)
{
    return mavlink_msg_openmbot_slam_wall_pack_chan(system_id, component_id, chan, msg, openmbot_slam_wall->time_us, openmbot_slam_wall->last_obs_us, openmbot_slam_wall->x0, openmbot_slam_wall->y0, openmbot_slam_wall->x1, openmbot_slam_wall->y1, openmbot_slam_wall->obs, openmbot_slam_wall->map_generation, openmbot_slam_wall->cycle, openmbot_slam_wall->wall_index, openmbot_slam_wall->wall_count, openmbot_slam_wall->k, openmbot_slam_wall->frame_id);
}

/**
 * @brief Encode a openmbot_slam_wall struct with provided status structure
 *
 * @param system_id ID of this system
 * @param component_id ID of this component (e.g. 200 for IMU)
 * @param status MAVLink status structure
 * @param msg The MAVLink message to compress the data into
 * @param openmbot_slam_wall C-struct to read the message contents from
 */
static inline uint16_t mavlink_msg_openmbot_slam_wall_encode_status(uint8_t system_id, uint8_t component_id, mavlink_status_t* _status, mavlink_message_t* msg, const mavlink_openmbot_slam_wall_t* openmbot_slam_wall)
{
    return mavlink_msg_openmbot_slam_wall_pack_status(system_id, component_id, _status, msg,  openmbot_slam_wall->time_us, openmbot_slam_wall->last_obs_us, openmbot_slam_wall->x0, openmbot_slam_wall->y0, openmbot_slam_wall->x1, openmbot_slam_wall->y1, openmbot_slam_wall->obs, openmbot_slam_wall->map_generation, openmbot_slam_wall->cycle, openmbot_slam_wall->wall_index, openmbot_slam_wall->wall_count, openmbot_slam_wall->k, openmbot_slam_wall->frame_id);
}

/**
 * @brief Send a openmbot_slam_wall message
 * @param chan MAVLink channel to send the message
 *
 * @param time_us [us] Device clock when this cycle's wall snapshot was taken.
 * @param last_obs_us [us] Device clock when the worker last saw this wall's observation count grow (creation time if new).
 * @param x0 [m] Segment start x in the map frame.
 * @param y0 [m] Segment start y.
 * @param x1 [m] Segment end x.
 * @param y1 [m] Segment end y.
 * @param obs  Observation count (confidence).
 * @param map_generation  Map generation of this wall list.
 * @param cycle  wall_cycle of the state message this list belongs to.
 * @param wall_index  Index within the cycle, 0..wall_count-1.
 * @param wall_count  Walls in this cycle.
 * @param k  Wall normal = k * 90 degrees (0..3).
 * @param frame_id  Map frame id, as in OPENMBOT_SLAM_STATE.
 */
#ifdef MAVLINK_USE_CONVENIENCE_FUNCTIONS

static inline void mavlink_msg_openmbot_slam_wall_send(mavlink_channel_t chan, uint64_t time_us, uint64_t last_obs_us, float x0, float y0, float x1, float y1, uint16_t obs, uint16_t map_generation, uint16_t cycle, uint8_t wall_index, uint8_t wall_count, uint8_t k, uint8_t frame_id)
{
#if MAVLINK_NEED_BYTE_SWAP || !MAVLINK_ALIGNED_FIELDS
    char buf[MAVLINK_MSG_ID_OPENMBOT_SLAM_WALL_LEN];
    _mav_put_uint64_t(buf, 0, time_us);
    _mav_put_uint64_t(buf, 8, last_obs_us);
    _mav_put_float(buf, 16, x0);
    _mav_put_float(buf, 20, y0);
    _mav_put_float(buf, 24, x1);
    _mav_put_float(buf, 28, y1);
    _mav_put_uint16_t(buf, 32, obs);
    _mav_put_uint16_t(buf, 34, map_generation);
    _mav_put_uint16_t(buf, 36, cycle);
    _mav_put_uint8_t(buf, 38, wall_index);
    _mav_put_uint8_t(buf, 39, wall_count);
    _mav_put_uint8_t(buf, 40, k);
    _mav_put_uint8_t(buf, 41, frame_id);

    _mav_finalize_message_chan_send(chan, MAVLINK_MSG_ID_OPENMBOT_SLAM_WALL, buf, MAVLINK_MSG_ID_OPENMBOT_SLAM_WALL_MIN_LEN, MAVLINK_MSG_ID_OPENMBOT_SLAM_WALL_LEN, MAVLINK_MSG_ID_OPENMBOT_SLAM_WALL_CRC);
#else
    mavlink_openmbot_slam_wall_t packet;
    packet.time_us = time_us;
    packet.last_obs_us = last_obs_us;
    packet.x0 = x0;
    packet.y0 = y0;
    packet.x1 = x1;
    packet.y1 = y1;
    packet.obs = obs;
    packet.map_generation = map_generation;
    packet.cycle = cycle;
    packet.wall_index = wall_index;
    packet.wall_count = wall_count;
    packet.k = k;
    packet.frame_id = frame_id;

    _mav_finalize_message_chan_send(chan, MAVLINK_MSG_ID_OPENMBOT_SLAM_WALL, (const char *)&packet, MAVLINK_MSG_ID_OPENMBOT_SLAM_WALL_MIN_LEN, MAVLINK_MSG_ID_OPENMBOT_SLAM_WALL_LEN, MAVLINK_MSG_ID_OPENMBOT_SLAM_WALL_CRC);
#endif
}

/**
 * @brief Send a openmbot_slam_wall message
 * @param chan MAVLink channel to send the message
 * @param struct The MAVLink struct to serialize
 */
static inline void mavlink_msg_openmbot_slam_wall_send_struct(mavlink_channel_t chan, const mavlink_openmbot_slam_wall_t* openmbot_slam_wall)
{
#if MAVLINK_NEED_BYTE_SWAP || !MAVLINK_ALIGNED_FIELDS
    mavlink_msg_openmbot_slam_wall_send(chan, openmbot_slam_wall->time_us, openmbot_slam_wall->last_obs_us, openmbot_slam_wall->x0, openmbot_slam_wall->y0, openmbot_slam_wall->x1, openmbot_slam_wall->y1, openmbot_slam_wall->obs, openmbot_slam_wall->map_generation, openmbot_slam_wall->cycle, openmbot_slam_wall->wall_index, openmbot_slam_wall->wall_count, openmbot_slam_wall->k, openmbot_slam_wall->frame_id);
#else
    _mav_finalize_message_chan_send(chan, MAVLINK_MSG_ID_OPENMBOT_SLAM_WALL, (const char *)openmbot_slam_wall, MAVLINK_MSG_ID_OPENMBOT_SLAM_WALL_MIN_LEN, MAVLINK_MSG_ID_OPENMBOT_SLAM_WALL_LEN, MAVLINK_MSG_ID_OPENMBOT_SLAM_WALL_CRC);
#endif
}

#if MAVLINK_MSG_ID_OPENMBOT_SLAM_WALL_LEN <= MAVLINK_MAX_PAYLOAD_LEN
/*
  This variant of _send() can be used to save stack space by reusing
  memory from the receive buffer.  The caller provides a
  mavlink_message_t which is the size of a full mavlink message. This
  is usually the receive buffer for the channel, and allows a reply to an
  incoming message with minimum stack space usage.
 */
static inline void mavlink_msg_openmbot_slam_wall_send_buf(mavlink_message_t *msgbuf, mavlink_channel_t chan,  uint64_t time_us, uint64_t last_obs_us, float x0, float y0, float x1, float y1, uint16_t obs, uint16_t map_generation, uint16_t cycle, uint8_t wall_index, uint8_t wall_count, uint8_t k, uint8_t frame_id)
{
#if MAVLINK_NEED_BYTE_SWAP || !MAVLINK_ALIGNED_FIELDS
    char *buf = (char *)msgbuf;
    _mav_put_uint64_t(buf, 0, time_us);
    _mav_put_uint64_t(buf, 8, last_obs_us);
    _mav_put_float(buf, 16, x0);
    _mav_put_float(buf, 20, y0);
    _mav_put_float(buf, 24, x1);
    _mav_put_float(buf, 28, y1);
    _mav_put_uint16_t(buf, 32, obs);
    _mav_put_uint16_t(buf, 34, map_generation);
    _mav_put_uint16_t(buf, 36, cycle);
    _mav_put_uint8_t(buf, 38, wall_index);
    _mav_put_uint8_t(buf, 39, wall_count);
    _mav_put_uint8_t(buf, 40, k);
    _mav_put_uint8_t(buf, 41, frame_id);

    _mav_finalize_message_chan_send(chan, MAVLINK_MSG_ID_OPENMBOT_SLAM_WALL, buf, MAVLINK_MSG_ID_OPENMBOT_SLAM_WALL_MIN_LEN, MAVLINK_MSG_ID_OPENMBOT_SLAM_WALL_LEN, MAVLINK_MSG_ID_OPENMBOT_SLAM_WALL_CRC);
#else
    mavlink_openmbot_slam_wall_t *packet = (mavlink_openmbot_slam_wall_t *)msgbuf;
    packet->time_us = time_us;
    packet->last_obs_us = last_obs_us;
    packet->x0 = x0;
    packet->y0 = y0;
    packet->x1 = x1;
    packet->y1 = y1;
    packet->obs = obs;
    packet->map_generation = map_generation;
    packet->cycle = cycle;
    packet->wall_index = wall_index;
    packet->wall_count = wall_count;
    packet->k = k;
    packet->frame_id = frame_id;

    _mav_finalize_message_chan_send(chan, MAVLINK_MSG_ID_OPENMBOT_SLAM_WALL, (const char *)packet, MAVLINK_MSG_ID_OPENMBOT_SLAM_WALL_MIN_LEN, MAVLINK_MSG_ID_OPENMBOT_SLAM_WALL_LEN, MAVLINK_MSG_ID_OPENMBOT_SLAM_WALL_CRC);
#endif
}
#endif

#endif

// MESSAGE OPENMBOT_SLAM_WALL UNPACKING


/**
 * @brief Get field time_us from openmbot_slam_wall message
 *
 * @return [us] Device clock when this cycle's wall snapshot was taken.
 */
static inline uint64_t mavlink_msg_openmbot_slam_wall_get_time_us(const mavlink_message_t* msg)
{
    return _MAV_RETURN_uint64_t(msg,  0);
}

/**
 * @brief Get field last_obs_us from openmbot_slam_wall message
 *
 * @return [us] Device clock when the worker last saw this wall's observation count grow (creation time if new).
 */
static inline uint64_t mavlink_msg_openmbot_slam_wall_get_last_obs_us(const mavlink_message_t* msg)
{
    return _MAV_RETURN_uint64_t(msg,  8);
}

/**
 * @brief Get field x0 from openmbot_slam_wall message
 *
 * @return [m] Segment start x in the map frame.
 */
static inline float mavlink_msg_openmbot_slam_wall_get_x0(const mavlink_message_t* msg)
{
    return _MAV_RETURN_float(msg,  16);
}

/**
 * @brief Get field y0 from openmbot_slam_wall message
 *
 * @return [m] Segment start y.
 */
static inline float mavlink_msg_openmbot_slam_wall_get_y0(const mavlink_message_t* msg)
{
    return _MAV_RETURN_float(msg,  20);
}

/**
 * @brief Get field x1 from openmbot_slam_wall message
 *
 * @return [m] Segment end x.
 */
static inline float mavlink_msg_openmbot_slam_wall_get_x1(const mavlink_message_t* msg)
{
    return _MAV_RETURN_float(msg,  24);
}

/**
 * @brief Get field y1 from openmbot_slam_wall message
 *
 * @return [m] Segment end y.
 */
static inline float mavlink_msg_openmbot_slam_wall_get_y1(const mavlink_message_t* msg)
{
    return _MAV_RETURN_float(msg,  28);
}

/**
 * @brief Get field obs from openmbot_slam_wall message
 *
 * @return  Observation count (confidence).
 */
static inline uint16_t mavlink_msg_openmbot_slam_wall_get_obs(const mavlink_message_t* msg)
{
    return _MAV_RETURN_uint16_t(msg,  32);
}

/**
 * @brief Get field map_generation from openmbot_slam_wall message
 *
 * @return  Map generation of this wall list.
 */
static inline uint16_t mavlink_msg_openmbot_slam_wall_get_map_generation(const mavlink_message_t* msg)
{
    return _MAV_RETURN_uint16_t(msg,  34);
}

/**
 * @brief Get field cycle from openmbot_slam_wall message
 *
 * @return  wall_cycle of the state message this list belongs to.
 */
static inline uint16_t mavlink_msg_openmbot_slam_wall_get_cycle(const mavlink_message_t* msg)
{
    return _MAV_RETURN_uint16_t(msg,  36);
}

/**
 * @brief Get field wall_index from openmbot_slam_wall message
 *
 * @return  Index within the cycle, 0..wall_count-1.
 */
static inline uint8_t mavlink_msg_openmbot_slam_wall_get_wall_index(const mavlink_message_t* msg)
{
    return _MAV_RETURN_uint8_t(msg,  38);
}

/**
 * @brief Get field wall_count from openmbot_slam_wall message
 *
 * @return  Walls in this cycle.
 */
static inline uint8_t mavlink_msg_openmbot_slam_wall_get_wall_count(const mavlink_message_t* msg)
{
    return _MAV_RETURN_uint8_t(msg,  39);
}

/**
 * @brief Get field k from openmbot_slam_wall message
 *
 * @return  Wall normal = k * 90 degrees (0..3).
 */
static inline uint8_t mavlink_msg_openmbot_slam_wall_get_k(const mavlink_message_t* msg)
{
    return _MAV_RETURN_uint8_t(msg,  40);
}

/**
 * @brief Get field frame_id from openmbot_slam_wall message
 *
 * @return  Map frame id, as in OPENMBOT_SLAM_STATE.
 */
static inline uint8_t mavlink_msg_openmbot_slam_wall_get_frame_id(const mavlink_message_t* msg)
{
    return _MAV_RETURN_uint8_t(msg,  41);
}

/**
 * @brief Decode a openmbot_slam_wall message into a struct
 *
 * @param msg The message to decode
 * @param openmbot_slam_wall C-struct to decode the message contents into
 */
static inline void mavlink_msg_openmbot_slam_wall_decode(const mavlink_message_t* msg, mavlink_openmbot_slam_wall_t* openmbot_slam_wall)
{
#if MAVLINK_NEED_BYTE_SWAP || !MAVLINK_ALIGNED_FIELDS
    openmbot_slam_wall->time_us = mavlink_msg_openmbot_slam_wall_get_time_us(msg);
    openmbot_slam_wall->last_obs_us = mavlink_msg_openmbot_slam_wall_get_last_obs_us(msg);
    openmbot_slam_wall->x0 = mavlink_msg_openmbot_slam_wall_get_x0(msg);
    openmbot_slam_wall->y0 = mavlink_msg_openmbot_slam_wall_get_y0(msg);
    openmbot_slam_wall->x1 = mavlink_msg_openmbot_slam_wall_get_x1(msg);
    openmbot_slam_wall->y1 = mavlink_msg_openmbot_slam_wall_get_y1(msg);
    openmbot_slam_wall->obs = mavlink_msg_openmbot_slam_wall_get_obs(msg);
    openmbot_slam_wall->map_generation = mavlink_msg_openmbot_slam_wall_get_map_generation(msg);
    openmbot_slam_wall->cycle = mavlink_msg_openmbot_slam_wall_get_cycle(msg);
    openmbot_slam_wall->wall_index = mavlink_msg_openmbot_slam_wall_get_wall_index(msg);
    openmbot_slam_wall->wall_count = mavlink_msg_openmbot_slam_wall_get_wall_count(msg);
    openmbot_slam_wall->k = mavlink_msg_openmbot_slam_wall_get_k(msg);
    openmbot_slam_wall->frame_id = mavlink_msg_openmbot_slam_wall_get_frame_id(msg);
#else
        uint8_t len = msg->len < MAVLINK_MSG_ID_OPENMBOT_SLAM_WALL_LEN? msg->len : MAVLINK_MSG_ID_OPENMBOT_SLAM_WALL_LEN;
        memset(openmbot_slam_wall, 0, MAVLINK_MSG_ID_OPENMBOT_SLAM_WALL_LEN);
    memcpy(openmbot_slam_wall, _MAV_PAYLOAD(msg), len);
#endif
}
