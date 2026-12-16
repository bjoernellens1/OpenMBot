#pragma once
// MESSAGE OPENMBOT_CONTACT_EVENT PACKING

#include <stdint.h>

#define MAVLINK_MSG_ID_OPENMBOT_CONTACT_EVENT 42280


typedef struct __mavlink_openmbot_contact_event_t {
 uint64_t time_us; /*< [us] Device clock (esp_timer) at the onset of the contact pulse, accelerometer sample time.*/
 uint32_t seq; /*<  Events since boot, 1 for the first.*/
 float peak_decel; /*< [m/s/s] Peak deceleration opposing the travel direction.*/
 float jerk; /*< [m/s/s/s] Steepest rise of the filtered pulse.*/
 float dv; /*< [m/s] Velocity lost in the pulse up to detection (a lower bound when the clipped flag is set).*/
 float confidence; /*<  0.45 to 1; does not separate hits from false events, do not gate on it.*/
 float sonar_range; /*< [m] Forward sonar range at the event, 0 when none.*/
 float speed; /*< [m/s] Wheel speed before the pulse, positive forward.*/
 uint8_t direction; /*<  0 none, 1 front, 2 front left, 3 front right, 4 rear, 5 rear left, 6 rear right.*/
 uint8_t sonar_state; /*<  0 absent (no echo), 1 stale, 2 near (valid, at most 0.30 m: expected), 3 far (valid and farther: the sonar missed it), 4 not applicable (rear contact).*/
 uint8_t flags; /*<  bit0 clipped samples seen in or before the pulse, bit1 masked by a lift hold that ended less than 1 s before the detection.*/
} mavlink_openmbot_contact_event_t;

#define MAVLINK_MSG_ID_OPENMBOT_CONTACT_EVENT_LEN 39
#define MAVLINK_MSG_ID_OPENMBOT_CONTACT_EVENT_MIN_LEN 39
#define MAVLINK_MSG_ID_42280_LEN 39
#define MAVLINK_MSG_ID_42280_MIN_LEN 39

#define MAVLINK_MSG_ID_OPENMBOT_CONTACT_EVENT_CRC 171
#define MAVLINK_MSG_ID_42280_CRC 171



#if MAVLINK_COMMAND_24BIT
#define MAVLINK_MESSAGE_INFO_OPENMBOT_CONTACT_EVENT { \
    42280, \
    "OPENMBOT_CONTACT_EVENT", \
    11, \
    {  { "time_us", NULL, MAVLINK_TYPE_UINT64_T, 0, 0, offsetof(mavlink_openmbot_contact_event_t, time_us) }, \
         { "seq", NULL, MAVLINK_TYPE_UINT32_T, 0, 8, offsetof(mavlink_openmbot_contact_event_t, seq) }, \
         { "peak_decel", NULL, MAVLINK_TYPE_FLOAT, 0, 12, offsetof(mavlink_openmbot_contact_event_t, peak_decel) }, \
         { "jerk", NULL, MAVLINK_TYPE_FLOAT, 0, 16, offsetof(mavlink_openmbot_contact_event_t, jerk) }, \
         { "dv", NULL, MAVLINK_TYPE_FLOAT, 0, 20, offsetof(mavlink_openmbot_contact_event_t, dv) }, \
         { "confidence", NULL, MAVLINK_TYPE_FLOAT, 0, 24, offsetof(mavlink_openmbot_contact_event_t, confidence) }, \
         { "sonar_range", NULL, MAVLINK_TYPE_FLOAT, 0, 28, offsetof(mavlink_openmbot_contact_event_t, sonar_range) }, \
         { "speed", NULL, MAVLINK_TYPE_FLOAT, 0, 32, offsetof(mavlink_openmbot_contact_event_t, speed) }, \
         { "direction", NULL, MAVLINK_TYPE_UINT8_T, 0, 36, offsetof(mavlink_openmbot_contact_event_t, direction) }, \
         { "sonar_state", NULL, MAVLINK_TYPE_UINT8_T, 0, 37, offsetof(mavlink_openmbot_contact_event_t, sonar_state) }, \
         { "flags", NULL, MAVLINK_TYPE_UINT8_T, 0, 38, offsetof(mavlink_openmbot_contact_event_t, flags) }, \
         } \
}
#else
#define MAVLINK_MESSAGE_INFO_OPENMBOT_CONTACT_EVENT { \
    "OPENMBOT_CONTACT_EVENT", \
    11, \
    {  { "time_us", NULL, MAVLINK_TYPE_UINT64_T, 0, 0, offsetof(mavlink_openmbot_contact_event_t, time_us) }, \
         { "seq", NULL, MAVLINK_TYPE_UINT32_T, 0, 8, offsetof(mavlink_openmbot_contact_event_t, seq) }, \
         { "peak_decel", NULL, MAVLINK_TYPE_FLOAT, 0, 12, offsetof(mavlink_openmbot_contact_event_t, peak_decel) }, \
         { "jerk", NULL, MAVLINK_TYPE_FLOAT, 0, 16, offsetof(mavlink_openmbot_contact_event_t, jerk) }, \
         { "dv", NULL, MAVLINK_TYPE_FLOAT, 0, 20, offsetof(mavlink_openmbot_contact_event_t, dv) }, \
         { "confidence", NULL, MAVLINK_TYPE_FLOAT, 0, 24, offsetof(mavlink_openmbot_contact_event_t, confidence) }, \
         { "sonar_range", NULL, MAVLINK_TYPE_FLOAT, 0, 28, offsetof(mavlink_openmbot_contact_event_t, sonar_range) }, \
         { "speed", NULL, MAVLINK_TYPE_FLOAT, 0, 32, offsetof(mavlink_openmbot_contact_event_t, speed) }, \
         { "direction", NULL, MAVLINK_TYPE_UINT8_T, 0, 36, offsetof(mavlink_openmbot_contact_event_t, direction) }, \
         { "sonar_state", NULL, MAVLINK_TYPE_UINT8_T, 0, 37, offsetof(mavlink_openmbot_contact_event_t, sonar_state) }, \
         { "flags", NULL, MAVLINK_TYPE_UINT8_T, 0, 38, offsetof(mavlink_openmbot_contact_event_t, flags) }, \
         } \
}
#endif

/**
 * @brief Pack a openmbot_contact_event message
 * @param system_id ID of this system
 * @param component_id ID of this component (e.g. 200 for IMU)
 * @param msg The MAVLink message to compress the data into
 *
 * @param time_us [us] Device clock (esp_timer) at the onset of the contact pulse, accelerometer sample time.
 * @param seq  Events since boot, 1 for the first.
 * @param peak_decel [m/s/s] Peak deceleration opposing the travel direction.
 * @param jerk [m/s/s/s] Steepest rise of the filtered pulse.
 * @param dv [m/s] Velocity lost in the pulse up to detection (a lower bound when the clipped flag is set).
 * @param confidence  0.45 to 1; does not separate hits from false events, do not gate on it.
 * @param sonar_range [m] Forward sonar range at the event, 0 when none.
 * @param speed [m/s] Wheel speed before the pulse, positive forward.
 * @param direction  0 none, 1 front, 2 front left, 3 front right, 4 rear, 5 rear left, 6 rear right.
 * @param sonar_state  0 absent (no echo), 1 stale, 2 near (valid, at most 0.30 m: expected), 3 far (valid and farther: the sonar missed it), 4 not applicable (rear contact).
 * @param flags  bit0 clipped samples seen in or before the pulse, bit1 masked by a lift hold that ended less than 1 s before the detection.
 * @return length of the message in bytes (excluding serial stream start sign)
 */
static inline uint16_t mavlink_msg_openmbot_contact_event_pack(uint8_t system_id, uint8_t component_id, mavlink_message_t* msg,
                               uint64_t time_us, uint32_t seq, float peak_decel, float jerk, float dv, float confidence, float sonar_range, float speed, uint8_t direction, uint8_t sonar_state, uint8_t flags)
{
#if MAVLINK_NEED_BYTE_SWAP || !MAVLINK_ALIGNED_FIELDS
    char buf[MAVLINK_MSG_ID_OPENMBOT_CONTACT_EVENT_LEN];
    _mav_put_uint64_t(buf, 0, time_us);
    _mav_put_uint32_t(buf, 8, seq);
    _mav_put_float(buf, 12, peak_decel);
    _mav_put_float(buf, 16, jerk);
    _mav_put_float(buf, 20, dv);
    _mav_put_float(buf, 24, confidence);
    _mav_put_float(buf, 28, sonar_range);
    _mav_put_float(buf, 32, speed);
    _mav_put_uint8_t(buf, 36, direction);
    _mav_put_uint8_t(buf, 37, sonar_state);
    _mav_put_uint8_t(buf, 38, flags);

        memcpy(_MAV_PAYLOAD_NON_CONST(msg), buf, MAVLINK_MSG_ID_OPENMBOT_CONTACT_EVENT_LEN);
#else
    mavlink_openmbot_contact_event_t packet;
    packet.time_us = time_us;
    packet.seq = seq;
    packet.peak_decel = peak_decel;
    packet.jerk = jerk;
    packet.dv = dv;
    packet.confidence = confidence;
    packet.sonar_range = sonar_range;
    packet.speed = speed;
    packet.direction = direction;
    packet.sonar_state = sonar_state;
    packet.flags = flags;

        memcpy(_MAV_PAYLOAD_NON_CONST(msg), &packet, MAVLINK_MSG_ID_OPENMBOT_CONTACT_EVENT_LEN);
#endif

    msg->msgid = MAVLINK_MSG_ID_OPENMBOT_CONTACT_EVENT;
    return mavlink_finalize_message(msg, system_id, component_id, MAVLINK_MSG_ID_OPENMBOT_CONTACT_EVENT_MIN_LEN, MAVLINK_MSG_ID_OPENMBOT_CONTACT_EVENT_LEN, MAVLINK_MSG_ID_OPENMBOT_CONTACT_EVENT_CRC);
}

/**
 * @brief Pack a openmbot_contact_event message
 * @param system_id ID of this system
 * @param component_id ID of this component (e.g. 200 for IMU)
 * @param status MAVLink status structure
 * @param msg The MAVLink message to compress the data into
 *
 * @param time_us [us] Device clock (esp_timer) at the onset of the contact pulse, accelerometer sample time.
 * @param seq  Events since boot, 1 for the first.
 * @param peak_decel [m/s/s] Peak deceleration opposing the travel direction.
 * @param jerk [m/s/s/s] Steepest rise of the filtered pulse.
 * @param dv [m/s] Velocity lost in the pulse up to detection (a lower bound when the clipped flag is set).
 * @param confidence  0.45 to 1; does not separate hits from false events, do not gate on it.
 * @param sonar_range [m] Forward sonar range at the event, 0 when none.
 * @param speed [m/s] Wheel speed before the pulse, positive forward.
 * @param direction  0 none, 1 front, 2 front left, 3 front right, 4 rear, 5 rear left, 6 rear right.
 * @param sonar_state  0 absent (no echo), 1 stale, 2 near (valid, at most 0.30 m: expected), 3 far (valid and farther: the sonar missed it), 4 not applicable (rear contact).
 * @param flags  bit0 clipped samples seen in or before the pulse, bit1 masked by a lift hold that ended less than 1 s before the detection.
 * @return length of the message in bytes (excluding serial stream start sign)
 */
static inline uint16_t mavlink_msg_openmbot_contact_event_pack_status(uint8_t system_id, uint8_t component_id, mavlink_status_t *_status, mavlink_message_t* msg,
                               uint64_t time_us, uint32_t seq, float peak_decel, float jerk, float dv, float confidence, float sonar_range, float speed, uint8_t direction, uint8_t sonar_state, uint8_t flags)
{
#if MAVLINK_NEED_BYTE_SWAP || !MAVLINK_ALIGNED_FIELDS
    char buf[MAVLINK_MSG_ID_OPENMBOT_CONTACT_EVENT_LEN];
    _mav_put_uint64_t(buf, 0, time_us);
    _mav_put_uint32_t(buf, 8, seq);
    _mav_put_float(buf, 12, peak_decel);
    _mav_put_float(buf, 16, jerk);
    _mav_put_float(buf, 20, dv);
    _mav_put_float(buf, 24, confidence);
    _mav_put_float(buf, 28, sonar_range);
    _mav_put_float(buf, 32, speed);
    _mav_put_uint8_t(buf, 36, direction);
    _mav_put_uint8_t(buf, 37, sonar_state);
    _mav_put_uint8_t(buf, 38, flags);

        memcpy(_MAV_PAYLOAD_NON_CONST(msg), buf, MAVLINK_MSG_ID_OPENMBOT_CONTACT_EVENT_LEN);
#else
    mavlink_openmbot_contact_event_t packet;
    packet.time_us = time_us;
    packet.seq = seq;
    packet.peak_decel = peak_decel;
    packet.jerk = jerk;
    packet.dv = dv;
    packet.confidence = confidence;
    packet.sonar_range = sonar_range;
    packet.speed = speed;
    packet.direction = direction;
    packet.sonar_state = sonar_state;
    packet.flags = flags;

        memcpy(_MAV_PAYLOAD_NON_CONST(msg), &packet, MAVLINK_MSG_ID_OPENMBOT_CONTACT_EVENT_LEN);
#endif

    msg->msgid = MAVLINK_MSG_ID_OPENMBOT_CONTACT_EVENT;
#if MAVLINK_CRC_EXTRA
    return mavlink_finalize_message_buffer(msg, system_id, component_id, _status, MAVLINK_MSG_ID_OPENMBOT_CONTACT_EVENT_MIN_LEN, MAVLINK_MSG_ID_OPENMBOT_CONTACT_EVENT_LEN, MAVLINK_MSG_ID_OPENMBOT_CONTACT_EVENT_CRC);
#else
    return mavlink_finalize_message_buffer(msg, system_id, component_id, _status, MAVLINK_MSG_ID_OPENMBOT_CONTACT_EVENT_MIN_LEN, MAVLINK_MSG_ID_OPENMBOT_CONTACT_EVENT_LEN);
#endif
}

/**
 * @brief Pack a openmbot_contact_event message on a channel
 * @param system_id ID of this system
 * @param component_id ID of this component (e.g. 200 for IMU)
 * @param chan The MAVLink channel this message will be sent over
 * @param msg The MAVLink message to compress the data into
 * @param time_us [us] Device clock (esp_timer) at the onset of the contact pulse, accelerometer sample time.
 * @param seq  Events since boot, 1 for the first.
 * @param peak_decel [m/s/s] Peak deceleration opposing the travel direction.
 * @param jerk [m/s/s/s] Steepest rise of the filtered pulse.
 * @param dv [m/s] Velocity lost in the pulse up to detection (a lower bound when the clipped flag is set).
 * @param confidence  0.45 to 1; does not separate hits from false events, do not gate on it.
 * @param sonar_range [m] Forward sonar range at the event, 0 when none.
 * @param speed [m/s] Wheel speed before the pulse, positive forward.
 * @param direction  0 none, 1 front, 2 front left, 3 front right, 4 rear, 5 rear left, 6 rear right.
 * @param sonar_state  0 absent (no echo), 1 stale, 2 near (valid, at most 0.30 m: expected), 3 far (valid and farther: the sonar missed it), 4 not applicable (rear contact).
 * @param flags  bit0 clipped samples seen in or before the pulse, bit1 masked by a lift hold that ended less than 1 s before the detection.
 * @return length of the message in bytes (excluding serial stream start sign)
 */
static inline uint16_t mavlink_msg_openmbot_contact_event_pack_chan(uint8_t system_id, uint8_t component_id, uint8_t chan,
                               mavlink_message_t* msg,
                                   uint64_t time_us,uint32_t seq,float peak_decel,float jerk,float dv,float confidence,float sonar_range,float speed,uint8_t direction,uint8_t sonar_state,uint8_t flags)
{
#if MAVLINK_NEED_BYTE_SWAP || !MAVLINK_ALIGNED_FIELDS
    char buf[MAVLINK_MSG_ID_OPENMBOT_CONTACT_EVENT_LEN];
    _mav_put_uint64_t(buf, 0, time_us);
    _mav_put_uint32_t(buf, 8, seq);
    _mav_put_float(buf, 12, peak_decel);
    _mav_put_float(buf, 16, jerk);
    _mav_put_float(buf, 20, dv);
    _mav_put_float(buf, 24, confidence);
    _mav_put_float(buf, 28, sonar_range);
    _mav_put_float(buf, 32, speed);
    _mav_put_uint8_t(buf, 36, direction);
    _mav_put_uint8_t(buf, 37, sonar_state);
    _mav_put_uint8_t(buf, 38, flags);

        memcpy(_MAV_PAYLOAD_NON_CONST(msg), buf, MAVLINK_MSG_ID_OPENMBOT_CONTACT_EVENT_LEN);
#else
    mavlink_openmbot_contact_event_t packet;
    packet.time_us = time_us;
    packet.seq = seq;
    packet.peak_decel = peak_decel;
    packet.jerk = jerk;
    packet.dv = dv;
    packet.confidence = confidence;
    packet.sonar_range = sonar_range;
    packet.speed = speed;
    packet.direction = direction;
    packet.sonar_state = sonar_state;
    packet.flags = flags;

        memcpy(_MAV_PAYLOAD_NON_CONST(msg), &packet, MAVLINK_MSG_ID_OPENMBOT_CONTACT_EVENT_LEN);
#endif

    msg->msgid = MAVLINK_MSG_ID_OPENMBOT_CONTACT_EVENT;
    return mavlink_finalize_message_chan(msg, system_id, component_id, chan, MAVLINK_MSG_ID_OPENMBOT_CONTACT_EVENT_MIN_LEN, MAVLINK_MSG_ID_OPENMBOT_CONTACT_EVENT_LEN, MAVLINK_MSG_ID_OPENMBOT_CONTACT_EVENT_CRC);
}

/**
 * @brief Encode a openmbot_contact_event struct
 *
 * @param system_id ID of this system
 * @param component_id ID of this component (e.g. 200 for IMU)
 * @param msg The MAVLink message to compress the data into
 * @param openmbot_contact_event C-struct to read the message contents from
 */
static inline uint16_t mavlink_msg_openmbot_contact_event_encode(uint8_t system_id, uint8_t component_id, mavlink_message_t* msg, const mavlink_openmbot_contact_event_t* openmbot_contact_event)
{
    return mavlink_msg_openmbot_contact_event_pack(system_id, component_id, msg, openmbot_contact_event->time_us, openmbot_contact_event->seq, openmbot_contact_event->peak_decel, openmbot_contact_event->jerk, openmbot_contact_event->dv, openmbot_contact_event->confidence, openmbot_contact_event->sonar_range, openmbot_contact_event->speed, openmbot_contact_event->direction, openmbot_contact_event->sonar_state, openmbot_contact_event->flags);
}

/**
 * @brief Encode a openmbot_contact_event struct on a channel
 *
 * @param system_id ID of this system
 * @param component_id ID of this component (e.g. 200 for IMU)
 * @param chan The MAVLink channel this message will be sent over
 * @param msg The MAVLink message to compress the data into
 * @param openmbot_contact_event C-struct to read the message contents from
 */
static inline uint16_t mavlink_msg_openmbot_contact_event_encode_chan(uint8_t system_id, uint8_t component_id, uint8_t chan, mavlink_message_t* msg, const mavlink_openmbot_contact_event_t* openmbot_contact_event)
{
    return mavlink_msg_openmbot_contact_event_pack_chan(system_id, component_id, chan, msg, openmbot_contact_event->time_us, openmbot_contact_event->seq, openmbot_contact_event->peak_decel, openmbot_contact_event->jerk, openmbot_contact_event->dv, openmbot_contact_event->confidence, openmbot_contact_event->sonar_range, openmbot_contact_event->speed, openmbot_contact_event->direction, openmbot_contact_event->sonar_state, openmbot_contact_event->flags);
}

/**
 * @brief Encode a openmbot_contact_event struct with provided status structure
 *
 * @param system_id ID of this system
 * @param component_id ID of this component (e.g. 200 for IMU)
 * @param status MAVLink status structure
 * @param msg The MAVLink message to compress the data into
 * @param openmbot_contact_event C-struct to read the message contents from
 */
static inline uint16_t mavlink_msg_openmbot_contact_event_encode_status(uint8_t system_id, uint8_t component_id, mavlink_status_t* _status, mavlink_message_t* msg, const mavlink_openmbot_contact_event_t* openmbot_contact_event)
{
    return mavlink_msg_openmbot_contact_event_pack_status(system_id, component_id, _status, msg,  openmbot_contact_event->time_us, openmbot_contact_event->seq, openmbot_contact_event->peak_decel, openmbot_contact_event->jerk, openmbot_contact_event->dv, openmbot_contact_event->confidence, openmbot_contact_event->sonar_range, openmbot_contact_event->speed, openmbot_contact_event->direction, openmbot_contact_event->sonar_state, openmbot_contact_event->flags);
}

/**
 * @brief Send a openmbot_contact_event message
 * @param chan MAVLink channel to send the message
 *
 * @param time_us [us] Device clock (esp_timer) at the onset of the contact pulse, accelerometer sample time.
 * @param seq  Events since boot, 1 for the first.
 * @param peak_decel [m/s/s] Peak deceleration opposing the travel direction.
 * @param jerk [m/s/s/s] Steepest rise of the filtered pulse.
 * @param dv [m/s] Velocity lost in the pulse up to detection (a lower bound when the clipped flag is set).
 * @param confidence  0.45 to 1; does not separate hits from false events, do not gate on it.
 * @param sonar_range [m] Forward sonar range at the event, 0 when none.
 * @param speed [m/s] Wheel speed before the pulse, positive forward.
 * @param direction  0 none, 1 front, 2 front left, 3 front right, 4 rear, 5 rear left, 6 rear right.
 * @param sonar_state  0 absent (no echo), 1 stale, 2 near (valid, at most 0.30 m: expected), 3 far (valid and farther: the sonar missed it), 4 not applicable (rear contact).
 * @param flags  bit0 clipped samples seen in or before the pulse, bit1 masked by a lift hold that ended less than 1 s before the detection.
 */
#ifdef MAVLINK_USE_CONVENIENCE_FUNCTIONS

static inline void mavlink_msg_openmbot_contact_event_send(mavlink_channel_t chan, uint64_t time_us, uint32_t seq, float peak_decel, float jerk, float dv, float confidence, float sonar_range, float speed, uint8_t direction, uint8_t sonar_state, uint8_t flags)
{
#if MAVLINK_NEED_BYTE_SWAP || !MAVLINK_ALIGNED_FIELDS
    char buf[MAVLINK_MSG_ID_OPENMBOT_CONTACT_EVENT_LEN];
    _mav_put_uint64_t(buf, 0, time_us);
    _mav_put_uint32_t(buf, 8, seq);
    _mav_put_float(buf, 12, peak_decel);
    _mav_put_float(buf, 16, jerk);
    _mav_put_float(buf, 20, dv);
    _mav_put_float(buf, 24, confidence);
    _mav_put_float(buf, 28, sonar_range);
    _mav_put_float(buf, 32, speed);
    _mav_put_uint8_t(buf, 36, direction);
    _mav_put_uint8_t(buf, 37, sonar_state);
    _mav_put_uint8_t(buf, 38, flags);

    _mav_finalize_message_chan_send(chan, MAVLINK_MSG_ID_OPENMBOT_CONTACT_EVENT, buf, MAVLINK_MSG_ID_OPENMBOT_CONTACT_EVENT_MIN_LEN, MAVLINK_MSG_ID_OPENMBOT_CONTACT_EVENT_LEN, MAVLINK_MSG_ID_OPENMBOT_CONTACT_EVENT_CRC);
#else
    mavlink_openmbot_contact_event_t packet;
    packet.time_us = time_us;
    packet.seq = seq;
    packet.peak_decel = peak_decel;
    packet.jerk = jerk;
    packet.dv = dv;
    packet.confidence = confidence;
    packet.sonar_range = sonar_range;
    packet.speed = speed;
    packet.direction = direction;
    packet.sonar_state = sonar_state;
    packet.flags = flags;

    _mav_finalize_message_chan_send(chan, MAVLINK_MSG_ID_OPENMBOT_CONTACT_EVENT, (const char *)&packet, MAVLINK_MSG_ID_OPENMBOT_CONTACT_EVENT_MIN_LEN, MAVLINK_MSG_ID_OPENMBOT_CONTACT_EVENT_LEN, MAVLINK_MSG_ID_OPENMBOT_CONTACT_EVENT_CRC);
#endif
}

/**
 * @brief Send a openmbot_contact_event message
 * @param chan MAVLink channel to send the message
 * @param struct The MAVLink struct to serialize
 */
static inline void mavlink_msg_openmbot_contact_event_send_struct(mavlink_channel_t chan, const mavlink_openmbot_contact_event_t* openmbot_contact_event)
{
#if MAVLINK_NEED_BYTE_SWAP || !MAVLINK_ALIGNED_FIELDS
    mavlink_msg_openmbot_contact_event_send(chan, openmbot_contact_event->time_us, openmbot_contact_event->seq, openmbot_contact_event->peak_decel, openmbot_contact_event->jerk, openmbot_contact_event->dv, openmbot_contact_event->confidence, openmbot_contact_event->sonar_range, openmbot_contact_event->speed, openmbot_contact_event->direction, openmbot_contact_event->sonar_state, openmbot_contact_event->flags);
#else
    _mav_finalize_message_chan_send(chan, MAVLINK_MSG_ID_OPENMBOT_CONTACT_EVENT, (const char *)openmbot_contact_event, MAVLINK_MSG_ID_OPENMBOT_CONTACT_EVENT_MIN_LEN, MAVLINK_MSG_ID_OPENMBOT_CONTACT_EVENT_LEN, MAVLINK_MSG_ID_OPENMBOT_CONTACT_EVENT_CRC);
#endif
}

#if MAVLINK_MSG_ID_OPENMBOT_CONTACT_EVENT_LEN <= MAVLINK_MAX_PAYLOAD_LEN
/*
  This variant of _send() can be used to save stack space by reusing
  memory from the receive buffer.  The caller provides a
  mavlink_message_t which is the size of a full mavlink message. This
  is usually the receive buffer for the channel, and allows a reply to an
  incoming message with minimum stack space usage.
 */
static inline void mavlink_msg_openmbot_contact_event_send_buf(mavlink_message_t *msgbuf, mavlink_channel_t chan,  uint64_t time_us, uint32_t seq, float peak_decel, float jerk, float dv, float confidence, float sonar_range, float speed, uint8_t direction, uint8_t sonar_state, uint8_t flags)
{
#if MAVLINK_NEED_BYTE_SWAP || !MAVLINK_ALIGNED_FIELDS
    char *buf = (char *)msgbuf;
    _mav_put_uint64_t(buf, 0, time_us);
    _mav_put_uint32_t(buf, 8, seq);
    _mav_put_float(buf, 12, peak_decel);
    _mav_put_float(buf, 16, jerk);
    _mav_put_float(buf, 20, dv);
    _mav_put_float(buf, 24, confidence);
    _mav_put_float(buf, 28, sonar_range);
    _mav_put_float(buf, 32, speed);
    _mav_put_uint8_t(buf, 36, direction);
    _mav_put_uint8_t(buf, 37, sonar_state);
    _mav_put_uint8_t(buf, 38, flags);

    _mav_finalize_message_chan_send(chan, MAVLINK_MSG_ID_OPENMBOT_CONTACT_EVENT, buf, MAVLINK_MSG_ID_OPENMBOT_CONTACT_EVENT_MIN_LEN, MAVLINK_MSG_ID_OPENMBOT_CONTACT_EVENT_LEN, MAVLINK_MSG_ID_OPENMBOT_CONTACT_EVENT_CRC);
#else
    mavlink_openmbot_contact_event_t *packet = (mavlink_openmbot_contact_event_t *)msgbuf;
    packet->time_us = time_us;
    packet->seq = seq;
    packet->peak_decel = peak_decel;
    packet->jerk = jerk;
    packet->dv = dv;
    packet->confidence = confidence;
    packet->sonar_range = sonar_range;
    packet->speed = speed;
    packet->direction = direction;
    packet->sonar_state = sonar_state;
    packet->flags = flags;

    _mav_finalize_message_chan_send(chan, MAVLINK_MSG_ID_OPENMBOT_CONTACT_EVENT, (const char *)packet, MAVLINK_MSG_ID_OPENMBOT_CONTACT_EVENT_MIN_LEN, MAVLINK_MSG_ID_OPENMBOT_CONTACT_EVENT_LEN, MAVLINK_MSG_ID_OPENMBOT_CONTACT_EVENT_CRC);
#endif
}
#endif

#endif

// MESSAGE OPENMBOT_CONTACT_EVENT UNPACKING


/**
 * @brief Get field time_us from openmbot_contact_event message
 *
 * @return [us] Device clock (esp_timer) at the onset of the contact pulse, accelerometer sample time.
 */
static inline uint64_t mavlink_msg_openmbot_contact_event_get_time_us(const mavlink_message_t* msg)
{
    return _MAV_RETURN_uint64_t(msg,  0);
}

/**
 * @brief Get field seq from openmbot_contact_event message
 *
 * @return  Events since boot, 1 for the first.
 */
static inline uint32_t mavlink_msg_openmbot_contact_event_get_seq(const mavlink_message_t* msg)
{
    return _MAV_RETURN_uint32_t(msg,  8);
}

/**
 * @brief Get field peak_decel from openmbot_contact_event message
 *
 * @return [m/s/s] Peak deceleration opposing the travel direction.
 */
static inline float mavlink_msg_openmbot_contact_event_get_peak_decel(const mavlink_message_t* msg)
{
    return _MAV_RETURN_float(msg,  12);
}

/**
 * @brief Get field jerk from openmbot_contact_event message
 *
 * @return [m/s/s/s] Steepest rise of the filtered pulse.
 */
static inline float mavlink_msg_openmbot_contact_event_get_jerk(const mavlink_message_t* msg)
{
    return _MAV_RETURN_float(msg,  16);
}

/**
 * @brief Get field dv from openmbot_contact_event message
 *
 * @return [m/s] Velocity lost in the pulse up to detection (a lower bound when the clipped flag is set).
 */
static inline float mavlink_msg_openmbot_contact_event_get_dv(const mavlink_message_t* msg)
{
    return _MAV_RETURN_float(msg,  20);
}

/**
 * @brief Get field confidence from openmbot_contact_event message
 *
 * @return  0.45 to 1; does not separate hits from false events, do not gate on it.
 */
static inline float mavlink_msg_openmbot_contact_event_get_confidence(const mavlink_message_t* msg)
{
    return _MAV_RETURN_float(msg,  24);
}

/**
 * @brief Get field sonar_range from openmbot_contact_event message
 *
 * @return [m] Forward sonar range at the event, 0 when none.
 */
static inline float mavlink_msg_openmbot_contact_event_get_sonar_range(const mavlink_message_t* msg)
{
    return _MAV_RETURN_float(msg,  28);
}

/**
 * @brief Get field speed from openmbot_contact_event message
 *
 * @return [m/s] Wheel speed before the pulse, positive forward.
 */
static inline float mavlink_msg_openmbot_contact_event_get_speed(const mavlink_message_t* msg)
{
    return _MAV_RETURN_float(msg,  32);
}

/**
 * @brief Get field direction from openmbot_contact_event message
 *
 * @return  0 none, 1 front, 2 front left, 3 front right, 4 rear, 5 rear left, 6 rear right.
 */
static inline uint8_t mavlink_msg_openmbot_contact_event_get_direction(const mavlink_message_t* msg)
{
    return _MAV_RETURN_uint8_t(msg,  36);
}

/**
 * @brief Get field sonar_state from openmbot_contact_event message
 *
 * @return  0 absent (no echo), 1 stale, 2 near (valid, at most 0.30 m: expected), 3 far (valid and farther: the sonar missed it), 4 not applicable (rear contact).
 */
static inline uint8_t mavlink_msg_openmbot_contact_event_get_sonar_state(const mavlink_message_t* msg)
{
    return _MAV_RETURN_uint8_t(msg,  37);
}

/**
 * @brief Get field flags from openmbot_contact_event message
 *
 * @return  bit0 clipped samples seen in or before the pulse, bit1 masked by a lift hold that ended less than 1 s before the detection.
 */
static inline uint8_t mavlink_msg_openmbot_contact_event_get_flags(const mavlink_message_t* msg)
{
    return _MAV_RETURN_uint8_t(msg,  38);
}

/**
 * @brief Decode a openmbot_contact_event message into a struct
 *
 * @param msg The message to decode
 * @param openmbot_contact_event C-struct to decode the message contents into
 */
static inline void mavlink_msg_openmbot_contact_event_decode(const mavlink_message_t* msg, mavlink_openmbot_contact_event_t* openmbot_contact_event)
{
#if MAVLINK_NEED_BYTE_SWAP || !MAVLINK_ALIGNED_FIELDS
    openmbot_contact_event->time_us = mavlink_msg_openmbot_contact_event_get_time_us(msg);
    openmbot_contact_event->seq = mavlink_msg_openmbot_contact_event_get_seq(msg);
    openmbot_contact_event->peak_decel = mavlink_msg_openmbot_contact_event_get_peak_decel(msg);
    openmbot_contact_event->jerk = mavlink_msg_openmbot_contact_event_get_jerk(msg);
    openmbot_contact_event->dv = mavlink_msg_openmbot_contact_event_get_dv(msg);
    openmbot_contact_event->confidence = mavlink_msg_openmbot_contact_event_get_confidence(msg);
    openmbot_contact_event->sonar_range = mavlink_msg_openmbot_contact_event_get_sonar_range(msg);
    openmbot_contact_event->speed = mavlink_msg_openmbot_contact_event_get_speed(msg);
    openmbot_contact_event->direction = mavlink_msg_openmbot_contact_event_get_direction(msg);
    openmbot_contact_event->sonar_state = mavlink_msg_openmbot_contact_event_get_sonar_state(msg);
    openmbot_contact_event->flags = mavlink_msg_openmbot_contact_event_get_flags(msg);
#else
        uint8_t len = msg->len < MAVLINK_MSG_ID_OPENMBOT_CONTACT_EVENT_LEN? msg->len : MAVLINK_MSG_ID_OPENMBOT_CONTACT_EVENT_LEN;
        memset(openmbot_contact_event, 0, MAVLINK_MSG_ID_OPENMBOT_CONTACT_EVENT_LEN);
    memcpy(openmbot_contact_event, _MAV_PAYLOAD(msg), len);
#endif
}
