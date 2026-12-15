#pragma once
// MESSAGE OPENMBOT_STATE PACKING

#include <stdint.h>

#define MAVLINK_MSG_ID_OPENMBOT_STATE 42000


typedef struct __mavlink_openmbot_state_t {
 uint32_t time_boot_ms; /*< [ms] Robot clock (esp_timer) of the newest sample.*/
 float yaw_gyro; /*< [rad] Gyro-only yaw, clockwise positive like ATTITUDE.yaw (FRD); 0 until the gyro has contributed.*/
 uint8_t colour[4]; /*<  Quad colour sensor get_color BYTE values, raw (meaning not yet mapped by the firmware).*/
 uint8_t quad_light; /*<  Last colour-sensor light mode written (0..127), 255 = none yet.*/
 uint8_t stop_reason; /*<  motion_stop_t of the latest disarm: 0 idle, 1 requested, 2 expired, 3 encoder stale, 4 wheel stalled, 5 session changed, 6 VM reset, 7 maintenance, 8 watchdog failure, 9 link lost.*/
 uint8_t flags; /*<  bit0 driving, bit1 armed, bit2 colour valid (fresh), bit3 gyro yaw valid, bit4 maintenance.*/
} mavlink_openmbot_state_t;

#define MAVLINK_MSG_ID_OPENMBOT_STATE_LEN 15
#define MAVLINK_MSG_ID_OPENMBOT_STATE_MIN_LEN 15
#define MAVLINK_MSG_ID_42000_LEN 15
#define MAVLINK_MSG_ID_42000_MIN_LEN 15

#define MAVLINK_MSG_ID_OPENMBOT_STATE_CRC 49
#define MAVLINK_MSG_ID_42000_CRC 49

#define MAVLINK_MSG_OPENMBOT_STATE_FIELD_COLOUR_LEN 4

#if MAVLINK_COMMAND_24BIT
#define MAVLINK_MESSAGE_INFO_OPENMBOT_STATE { \
    42000, \
    "OPENMBOT_STATE", \
    6, \
    {  { "time_boot_ms", NULL, MAVLINK_TYPE_UINT32_T, 0, 0, offsetof(mavlink_openmbot_state_t, time_boot_ms) }, \
         { "yaw_gyro", NULL, MAVLINK_TYPE_FLOAT, 0, 4, offsetof(mavlink_openmbot_state_t, yaw_gyro) }, \
         { "colour", NULL, MAVLINK_TYPE_UINT8_T, 4, 8, offsetof(mavlink_openmbot_state_t, colour) }, \
         { "quad_light", NULL, MAVLINK_TYPE_UINT8_T, 0, 12, offsetof(mavlink_openmbot_state_t, quad_light) }, \
         { "stop_reason", NULL, MAVLINK_TYPE_UINT8_T, 0, 13, offsetof(mavlink_openmbot_state_t, stop_reason) }, \
         { "flags", NULL, MAVLINK_TYPE_UINT8_T, 0, 14, offsetof(mavlink_openmbot_state_t, flags) }, \
         } \
}
#else
#define MAVLINK_MESSAGE_INFO_OPENMBOT_STATE { \
    "OPENMBOT_STATE", \
    6, \
    {  { "time_boot_ms", NULL, MAVLINK_TYPE_UINT32_T, 0, 0, offsetof(mavlink_openmbot_state_t, time_boot_ms) }, \
         { "yaw_gyro", NULL, MAVLINK_TYPE_FLOAT, 0, 4, offsetof(mavlink_openmbot_state_t, yaw_gyro) }, \
         { "colour", NULL, MAVLINK_TYPE_UINT8_T, 4, 8, offsetof(mavlink_openmbot_state_t, colour) }, \
         { "quad_light", NULL, MAVLINK_TYPE_UINT8_T, 0, 12, offsetof(mavlink_openmbot_state_t, quad_light) }, \
         { "stop_reason", NULL, MAVLINK_TYPE_UINT8_T, 0, 13, offsetof(mavlink_openmbot_state_t, stop_reason) }, \
         { "flags", NULL, MAVLINK_TYPE_UINT8_T, 0, 14, offsetof(mavlink_openmbot_state_t, flags) }, \
         } \
}
#endif

/**
 * @brief Pack a openmbot_state message
 * @param system_id ID of this system
 * @param component_id ID of this component (e.g. 200 for IMU)
 * @param msg The MAVLink message to compress the data into
 *
 * @param time_boot_ms [ms] Robot clock (esp_timer) of the newest sample.
 * @param yaw_gyro [rad] Gyro-only yaw, clockwise positive like ATTITUDE.yaw (FRD); 0 until the gyro has contributed.
 * @param colour  Quad colour sensor get_color BYTE values, raw (meaning not yet mapped by the firmware).
 * @param quad_light  Last colour-sensor light mode written (0..127), 255 = none yet.
 * @param stop_reason  motion_stop_t of the latest disarm: 0 idle, 1 requested, 2 expired, 3 encoder stale, 4 wheel stalled, 5 session changed, 6 VM reset, 7 maintenance, 8 watchdog failure, 9 link lost.
 * @param flags  bit0 driving, bit1 armed, bit2 colour valid (fresh), bit3 gyro yaw valid, bit4 maintenance.
 * @return length of the message in bytes (excluding serial stream start sign)
 */
static inline uint16_t mavlink_msg_openmbot_state_pack(uint8_t system_id, uint8_t component_id, mavlink_message_t* msg,
                               uint32_t time_boot_ms, float yaw_gyro, const uint8_t *colour, uint8_t quad_light, uint8_t stop_reason, uint8_t flags)
{
#if MAVLINK_NEED_BYTE_SWAP || !MAVLINK_ALIGNED_FIELDS
    char buf[MAVLINK_MSG_ID_OPENMBOT_STATE_LEN];
    _mav_put_uint32_t(buf, 0, time_boot_ms);
    _mav_put_float(buf, 4, yaw_gyro);
    _mav_put_uint8_t(buf, 12, quad_light);
    _mav_put_uint8_t(buf, 13, stop_reason);
    _mav_put_uint8_t(buf, 14, flags);
    _mav_put_uint8_t_array(buf, 8, colour, 4);
        memcpy(_MAV_PAYLOAD_NON_CONST(msg), buf, MAVLINK_MSG_ID_OPENMBOT_STATE_LEN);
#else
    mavlink_openmbot_state_t packet;
    packet.time_boot_ms = time_boot_ms;
    packet.yaw_gyro = yaw_gyro;
    packet.quad_light = quad_light;
    packet.stop_reason = stop_reason;
    packet.flags = flags;
    mav_array_memcpy(packet.colour, colour, sizeof(uint8_t)*4);
        memcpy(_MAV_PAYLOAD_NON_CONST(msg), &packet, MAVLINK_MSG_ID_OPENMBOT_STATE_LEN);
#endif

    msg->msgid = MAVLINK_MSG_ID_OPENMBOT_STATE;
    return mavlink_finalize_message(msg, system_id, component_id, MAVLINK_MSG_ID_OPENMBOT_STATE_MIN_LEN, MAVLINK_MSG_ID_OPENMBOT_STATE_LEN, MAVLINK_MSG_ID_OPENMBOT_STATE_CRC);
}

/**
 * @brief Pack a openmbot_state message
 * @param system_id ID of this system
 * @param component_id ID of this component (e.g. 200 for IMU)
 * @param status MAVLink status structure
 * @param msg The MAVLink message to compress the data into
 *
 * @param time_boot_ms [ms] Robot clock (esp_timer) of the newest sample.
 * @param yaw_gyro [rad] Gyro-only yaw, clockwise positive like ATTITUDE.yaw (FRD); 0 until the gyro has contributed.
 * @param colour  Quad colour sensor get_color BYTE values, raw (meaning not yet mapped by the firmware).
 * @param quad_light  Last colour-sensor light mode written (0..127), 255 = none yet.
 * @param stop_reason  motion_stop_t of the latest disarm: 0 idle, 1 requested, 2 expired, 3 encoder stale, 4 wheel stalled, 5 session changed, 6 VM reset, 7 maintenance, 8 watchdog failure, 9 link lost.
 * @param flags  bit0 driving, bit1 armed, bit2 colour valid (fresh), bit3 gyro yaw valid, bit4 maintenance.
 * @return length of the message in bytes (excluding serial stream start sign)
 */
static inline uint16_t mavlink_msg_openmbot_state_pack_status(uint8_t system_id, uint8_t component_id, mavlink_status_t *_status, mavlink_message_t* msg,
                               uint32_t time_boot_ms, float yaw_gyro, const uint8_t *colour, uint8_t quad_light, uint8_t stop_reason, uint8_t flags)
{
#if MAVLINK_NEED_BYTE_SWAP || !MAVLINK_ALIGNED_FIELDS
    char buf[MAVLINK_MSG_ID_OPENMBOT_STATE_LEN];
    _mav_put_uint32_t(buf, 0, time_boot_ms);
    _mav_put_float(buf, 4, yaw_gyro);
    _mav_put_uint8_t(buf, 12, quad_light);
    _mav_put_uint8_t(buf, 13, stop_reason);
    _mav_put_uint8_t(buf, 14, flags);
    _mav_put_uint8_t_array(buf, 8, colour, 4);
        memcpy(_MAV_PAYLOAD_NON_CONST(msg), buf, MAVLINK_MSG_ID_OPENMBOT_STATE_LEN);
#else
    mavlink_openmbot_state_t packet;
    packet.time_boot_ms = time_boot_ms;
    packet.yaw_gyro = yaw_gyro;
    packet.quad_light = quad_light;
    packet.stop_reason = stop_reason;
    packet.flags = flags;
    mav_array_memcpy(packet.colour, colour, sizeof(uint8_t)*4);
        memcpy(_MAV_PAYLOAD_NON_CONST(msg), &packet, MAVLINK_MSG_ID_OPENMBOT_STATE_LEN);
#endif

    msg->msgid = MAVLINK_MSG_ID_OPENMBOT_STATE;
#if MAVLINK_CRC_EXTRA
    return mavlink_finalize_message_buffer(msg, system_id, component_id, _status, MAVLINK_MSG_ID_OPENMBOT_STATE_MIN_LEN, MAVLINK_MSG_ID_OPENMBOT_STATE_LEN, MAVLINK_MSG_ID_OPENMBOT_STATE_CRC);
#else
    return mavlink_finalize_message_buffer(msg, system_id, component_id, _status, MAVLINK_MSG_ID_OPENMBOT_STATE_MIN_LEN, MAVLINK_MSG_ID_OPENMBOT_STATE_LEN);
#endif
}

/**
 * @brief Pack a openmbot_state message on a channel
 * @param system_id ID of this system
 * @param component_id ID of this component (e.g. 200 for IMU)
 * @param chan The MAVLink channel this message will be sent over
 * @param msg The MAVLink message to compress the data into
 * @param time_boot_ms [ms] Robot clock (esp_timer) of the newest sample.
 * @param yaw_gyro [rad] Gyro-only yaw, clockwise positive like ATTITUDE.yaw (FRD); 0 until the gyro has contributed.
 * @param colour  Quad colour sensor get_color BYTE values, raw (meaning not yet mapped by the firmware).
 * @param quad_light  Last colour-sensor light mode written (0..127), 255 = none yet.
 * @param stop_reason  motion_stop_t of the latest disarm: 0 idle, 1 requested, 2 expired, 3 encoder stale, 4 wheel stalled, 5 session changed, 6 VM reset, 7 maintenance, 8 watchdog failure, 9 link lost.
 * @param flags  bit0 driving, bit1 armed, bit2 colour valid (fresh), bit3 gyro yaw valid, bit4 maintenance.
 * @return length of the message in bytes (excluding serial stream start sign)
 */
static inline uint16_t mavlink_msg_openmbot_state_pack_chan(uint8_t system_id, uint8_t component_id, uint8_t chan,
                               mavlink_message_t* msg,
                                   uint32_t time_boot_ms,float yaw_gyro,const uint8_t *colour,uint8_t quad_light,uint8_t stop_reason,uint8_t flags)
{
#if MAVLINK_NEED_BYTE_SWAP || !MAVLINK_ALIGNED_FIELDS
    char buf[MAVLINK_MSG_ID_OPENMBOT_STATE_LEN];
    _mav_put_uint32_t(buf, 0, time_boot_ms);
    _mav_put_float(buf, 4, yaw_gyro);
    _mav_put_uint8_t(buf, 12, quad_light);
    _mav_put_uint8_t(buf, 13, stop_reason);
    _mav_put_uint8_t(buf, 14, flags);
    _mav_put_uint8_t_array(buf, 8, colour, 4);
        memcpy(_MAV_PAYLOAD_NON_CONST(msg), buf, MAVLINK_MSG_ID_OPENMBOT_STATE_LEN);
#else
    mavlink_openmbot_state_t packet;
    packet.time_boot_ms = time_boot_ms;
    packet.yaw_gyro = yaw_gyro;
    packet.quad_light = quad_light;
    packet.stop_reason = stop_reason;
    packet.flags = flags;
    mav_array_memcpy(packet.colour, colour, sizeof(uint8_t)*4);
        memcpy(_MAV_PAYLOAD_NON_CONST(msg), &packet, MAVLINK_MSG_ID_OPENMBOT_STATE_LEN);
#endif

    msg->msgid = MAVLINK_MSG_ID_OPENMBOT_STATE;
    return mavlink_finalize_message_chan(msg, system_id, component_id, chan, MAVLINK_MSG_ID_OPENMBOT_STATE_MIN_LEN, MAVLINK_MSG_ID_OPENMBOT_STATE_LEN, MAVLINK_MSG_ID_OPENMBOT_STATE_CRC);
}

/**
 * @brief Encode a openmbot_state struct
 *
 * @param system_id ID of this system
 * @param component_id ID of this component (e.g. 200 for IMU)
 * @param msg The MAVLink message to compress the data into
 * @param openmbot_state C-struct to read the message contents from
 */
static inline uint16_t mavlink_msg_openmbot_state_encode(uint8_t system_id, uint8_t component_id, mavlink_message_t* msg, const mavlink_openmbot_state_t* openmbot_state)
{
    return mavlink_msg_openmbot_state_pack(system_id, component_id, msg, openmbot_state->time_boot_ms, openmbot_state->yaw_gyro, openmbot_state->colour, openmbot_state->quad_light, openmbot_state->stop_reason, openmbot_state->flags);
}

/**
 * @brief Encode a openmbot_state struct on a channel
 *
 * @param system_id ID of this system
 * @param component_id ID of this component (e.g. 200 for IMU)
 * @param chan The MAVLink channel this message will be sent over
 * @param msg The MAVLink message to compress the data into
 * @param openmbot_state C-struct to read the message contents from
 */
static inline uint16_t mavlink_msg_openmbot_state_encode_chan(uint8_t system_id, uint8_t component_id, uint8_t chan, mavlink_message_t* msg, const mavlink_openmbot_state_t* openmbot_state)
{
    return mavlink_msg_openmbot_state_pack_chan(system_id, component_id, chan, msg, openmbot_state->time_boot_ms, openmbot_state->yaw_gyro, openmbot_state->colour, openmbot_state->quad_light, openmbot_state->stop_reason, openmbot_state->flags);
}

/**
 * @brief Encode a openmbot_state struct with provided status structure
 *
 * @param system_id ID of this system
 * @param component_id ID of this component (e.g. 200 for IMU)
 * @param status MAVLink status structure
 * @param msg The MAVLink message to compress the data into
 * @param openmbot_state C-struct to read the message contents from
 */
static inline uint16_t mavlink_msg_openmbot_state_encode_status(uint8_t system_id, uint8_t component_id, mavlink_status_t* _status, mavlink_message_t* msg, const mavlink_openmbot_state_t* openmbot_state)
{
    return mavlink_msg_openmbot_state_pack_status(system_id, component_id, _status, msg,  openmbot_state->time_boot_ms, openmbot_state->yaw_gyro, openmbot_state->colour, openmbot_state->quad_light, openmbot_state->stop_reason, openmbot_state->flags);
}

/**
 * @brief Send a openmbot_state message
 * @param chan MAVLink channel to send the message
 *
 * @param time_boot_ms [ms] Robot clock (esp_timer) of the newest sample.
 * @param yaw_gyro [rad] Gyro-only yaw, clockwise positive like ATTITUDE.yaw (FRD); 0 until the gyro has contributed.
 * @param colour  Quad colour sensor get_color BYTE values, raw (meaning not yet mapped by the firmware).
 * @param quad_light  Last colour-sensor light mode written (0..127), 255 = none yet.
 * @param stop_reason  motion_stop_t of the latest disarm: 0 idle, 1 requested, 2 expired, 3 encoder stale, 4 wheel stalled, 5 session changed, 6 VM reset, 7 maintenance, 8 watchdog failure, 9 link lost.
 * @param flags  bit0 driving, bit1 armed, bit2 colour valid (fresh), bit3 gyro yaw valid, bit4 maintenance.
 */
#ifdef MAVLINK_USE_CONVENIENCE_FUNCTIONS

static inline void mavlink_msg_openmbot_state_send(mavlink_channel_t chan, uint32_t time_boot_ms, float yaw_gyro, const uint8_t *colour, uint8_t quad_light, uint8_t stop_reason, uint8_t flags)
{
#if MAVLINK_NEED_BYTE_SWAP || !MAVLINK_ALIGNED_FIELDS
    char buf[MAVLINK_MSG_ID_OPENMBOT_STATE_LEN];
    _mav_put_uint32_t(buf, 0, time_boot_ms);
    _mav_put_float(buf, 4, yaw_gyro);
    _mav_put_uint8_t(buf, 12, quad_light);
    _mav_put_uint8_t(buf, 13, stop_reason);
    _mav_put_uint8_t(buf, 14, flags);
    _mav_put_uint8_t_array(buf, 8, colour, 4);
    _mav_finalize_message_chan_send(chan, MAVLINK_MSG_ID_OPENMBOT_STATE, buf, MAVLINK_MSG_ID_OPENMBOT_STATE_MIN_LEN, MAVLINK_MSG_ID_OPENMBOT_STATE_LEN, MAVLINK_MSG_ID_OPENMBOT_STATE_CRC);
#else
    mavlink_openmbot_state_t packet;
    packet.time_boot_ms = time_boot_ms;
    packet.yaw_gyro = yaw_gyro;
    packet.quad_light = quad_light;
    packet.stop_reason = stop_reason;
    packet.flags = flags;
    mav_array_memcpy(packet.colour, colour, sizeof(uint8_t)*4);
    _mav_finalize_message_chan_send(chan, MAVLINK_MSG_ID_OPENMBOT_STATE, (const char *)&packet, MAVLINK_MSG_ID_OPENMBOT_STATE_MIN_LEN, MAVLINK_MSG_ID_OPENMBOT_STATE_LEN, MAVLINK_MSG_ID_OPENMBOT_STATE_CRC);
#endif
}

/**
 * @brief Send a openmbot_state message
 * @param chan MAVLink channel to send the message
 * @param struct The MAVLink struct to serialize
 */
static inline void mavlink_msg_openmbot_state_send_struct(mavlink_channel_t chan, const mavlink_openmbot_state_t* openmbot_state)
{
#if MAVLINK_NEED_BYTE_SWAP || !MAVLINK_ALIGNED_FIELDS
    mavlink_msg_openmbot_state_send(chan, openmbot_state->time_boot_ms, openmbot_state->yaw_gyro, openmbot_state->colour, openmbot_state->quad_light, openmbot_state->stop_reason, openmbot_state->flags);
#else
    _mav_finalize_message_chan_send(chan, MAVLINK_MSG_ID_OPENMBOT_STATE, (const char *)openmbot_state, MAVLINK_MSG_ID_OPENMBOT_STATE_MIN_LEN, MAVLINK_MSG_ID_OPENMBOT_STATE_LEN, MAVLINK_MSG_ID_OPENMBOT_STATE_CRC);
#endif
}

#if MAVLINK_MSG_ID_OPENMBOT_STATE_LEN <= MAVLINK_MAX_PAYLOAD_LEN
/*
  This variant of _send() can be used to save stack space by reusing
  memory from the receive buffer.  The caller provides a
  mavlink_message_t which is the size of a full mavlink message. This
  is usually the receive buffer for the channel, and allows a reply to an
  incoming message with minimum stack space usage.
 */
static inline void mavlink_msg_openmbot_state_send_buf(mavlink_message_t *msgbuf, mavlink_channel_t chan,  uint32_t time_boot_ms, float yaw_gyro, const uint8_t *colour, uint8_t quad_light, uint8_t stop_reason, uint8_t flags)
{
#if MAVLINK_NEED_BYTE_SWAP || !MAVLINK_ALIGNED_FIELDS
    char *buf = (char *)msgbuf;
    _mav_put_uint32_t(buf, 0, time_boot_ms);
    _mav_put_float(buf, 4, yaw_gyro);
    _mav_put_uint8_t(buf, 12, quad_light);
    _mav_put_uint8_t(buf, 13, stop_reason);
    _mav_put_uint8_t(buf, 14, flags);
    _mav_put_uint8_t_array(buf, 8, colour, 4);
    _mav_finalize_message_chan_send(chan, MAVLINK_MSG_ID_OPENMBOT_STATE, buf, MAVLINK_MSG_ID_OPENMBOT_STATE_MIN_LEN, MAVLINK_MSG_ID_OPENMBOT_STATE_LEN, MAVLINK_MSG_ID_OPENMBOT_STATE_CRC);
#else
    mavlink_openmbot_state_t *packet = (mavlink_openmbot_state_t *)msgbuf;
    packet->time_boot_ms = time_boot_ms;
    packet->yaw_gyro = yaw_gyro;
    packet->quad_light = quad_light;
    packet->stop_reason = stop_reason;
    packet->flags = flags;
    mav_array_memcpy(packet->colour, colour, sizeof(uint8_t)*4);
    _mav_finalize_message_chan_send(chan, MAVLINK_MSG_ID_OPENMBOT_STATE, (const char *)packet, MAVLINK_MSG_ID_OPENMBOT_STATE_MIN_LEN, MAVLINK_MSG_ID_OPENMBOT_STATE_LEN, MAVLINK_MSG_ID_OPENMBOT_STATE_CRC);
#endif
}
#endif

#endif

// MESSAGE OPENMBOT_STATE UNPACKING


/**
 * @brief Get field time_boot_ms from openmbot_state message
 *
 * @return [ms] Robot clock (esp_timer) of the newest sample.
 */
static inline uint32_t mavlink_msg_openmbot_state_get_time_boot_ms(const mavlink_message_t* msg)
{
    return _MAV_RETURN_uint32_t(msg,  0);
}

/**
 * @brief Get field yaw_gyro from openmbot_state message
 *
 * @return [rad] Gyro-only yaw, clockwise positive like ATTITUDE.yaw (FRD); 0 until the gyro has contributed.
 */
static inline float mavlink_msg_openmbot_state_get_yaw_gyro(const mavlink_message_t* msg)
{
    return _MAV_RETURN_float(msg,  4);
}

/**
 * @brief Get field colour from openmbot_state message
 *
 * @return  Quad colour sensor get_color BYTE values, raw (meaning not yet mapped by the firmware).
 */
static inline uint16_t mavlink_msg_openmbot_state_get_colour(const mavlink_message_t* msg, uint8_t *colour)
{
    return _MAV_RETURN_uint8_t_array(msg, colour, 4,  8);
}

/**
 * @brief Get field quad_light from openmbot_state message
 *
 * @return  Last colour-sensor light mode written (0..127), 255 = none yet.
 */
static inline uint8_t mavlink_msg_openmbot_state_get_quad_light(const mavlink_message_t* msg)
{
    return _MAV_RETURN_uint8_t(msg,  12);
}

/**
 * @brief Get field stop_reason from openmbot_state message
 *
 * @return  motion_stop_t of the latest disarm: 0 idle, 1 requested, 2 expired, 3 encoder stale, 4 wheel stalled, 5 session changed, 6 VM reset, 7 maintenance, 8 watchdog failure, 9 link lost.
 */
static inline uint8_t mavlink_msg_openmbot_state_get_stop_reason(const mavlink_message_t* msg)
{
    return _MAV_RETURN_uint8_t(msg,  13);
}

/**
 * @brief Get field flags from openmbot_state message
 *
 * @return  bit0 driving, bit1 armed, bit2 colour valid (fresh), bit3 gyro yaw valid, bit4 maintenance.
 */
static inline uint8_t mavlink_msg_openmbot_state_get_flags(const mavlink_message_t* msg)
{
    return _MAV_RETURN_uint8_t(msg,  14);
}

/**
 * @brief Decode a openmbot_state message into a struct
 *
 * @param msg The message to decode
 * @param openmbot_state C-struct to decode the message contents into
 */
static inline void mavlink_msg_openmbot_state_decode(const mavlink_message_t* msg, mavlink_openmbot_state_t* openmbot_state)
{
#if MAVLINK_NEED_BYTE_SWAP || !MAVLINK_ALIGNED_FIELDS
    openmbot_state->time_boot_ms = mavlink_msg_openmbot_state_get_time_boot_ms(msg);
    openmbot_state->yaw_gyro = mavlink_msg_openmbot_state_get_yaw_gyro(msg);
    mavlink_msg_openmbot_state_get_colour(msg, openmbot_state->colour);
    openmbot_state->quad_light = mavlink_msg_openmbot_state_get_quad_light(msg);
    openmbot_state->stop_reason = mavlink_msg_openmbot_state_get_stop_reason(msg);
    openmbot_state->flags = mavlink_msg_openmbot_state_get_flags(msg);
#else
        uint8_t len = msg->len < MAVLINK_MSG_ID_OPENMBOT_STATE_LEN? msg->len : MAVLINK_MSG_ID_OPENMBOT_STATE_LEN;
        memset(openmbot_state, 0, MAVLINK_MSG_ID_OPENMBOT_STATE_LEN);
    memcpy(openmbot_state, _MAV_PAYLOAD(msg), len);
#endif
}
