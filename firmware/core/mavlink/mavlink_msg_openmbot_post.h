#pragma once
// MESSAGE OPENMBOT_POST PACKING

#include <stdint.h>

#define MAVLINK_MSG_ID_OPENMBOT_POST 42200


typedef struct __mavlink_openmbot_post_t {
 uint32_t time_boot_ms; /*< [ms] Robot clock of the last record update.*/
 uint8_t outcome; /*<  0 none, 1 ok, 2 warn, 3 fail.*/
 uint8_t trigger; /*<  0 power-on, 1 first boot after an install, 2 plain boot, 3 on demand.*/
 uint8_t flags; /*<  bit0 the motor twitch was part of the run, bit1 running (results still arriving).*/
 uint8_t seq; /*<  Runs since power-on.*/
 uint8_t count_ok; /*<  Checks with result ok.*/
 uint8_t count_warn; /*<  Checks with result warn.*/
 uint8_t count_fail; /*<  Checks with result fail.*/
 uint8_t count_skipped; /*<  Checks skipped.*/
 uint8_t results[16]; /*<  Per check (cpu, i2c, imu, wifi, mavlink, shield, battery, sonar, color, lcd, leds, motor_left, motor_right, audio, 2 unused): 0 not run, 1 ok, 2 warn, 3 fail, 4 skipped.*/
 uint8_t reasons[16]; /*<  Per check reason code: 0 none, 1 absent, 2 out of range, 3 wrong identity, 4 no movement, 5 wrong direction, 6 aborted, 7 busy, 8 prerequisite, 9 battery, 10 tilt, 11 moving, 12 switched off, 13 weak, 14 net displacement, 15 stale, 16 other.*/
} mavlink_openmbot_post_t;

#define MAVLINK_MSG_ID_OPENMBOT_POST_LEN 44
#define MAVLINK_MSG_ID_OPENMBOT_POST_MIN_LEN 44
#define MAVLINK_MSG_ID_42200_LEN 44
#define MAVLINK_MSG_ID_42200_MIN_LEN 44

#define MAVLINK_MSG_ID_OPENMBOT_POST_CRC 20
#define MAVLINK_MSG_ID_42200_CRC 20

#define MAVLINK_MSG_OPENMBOT_POST_FIELD_RESULTS_LEN 16
#define MAVLINK_MSG_OPENMBOT_POST_FIELD_REASONS_LEN 16

#if MAVLINK_COMMAND_24BIT
#define MAVLINK_MESSAGE_INFO_OPENMBOT_POST { \
    42200, \
    "OPENMBOT_POST", \
    11, \
    {  { "time_boot_ms", NULL, MAVLINK_TYPE_UINT32_T, 0, 0, offsetof(mavlink_openmbot_post_t, time_boot_ms) }, \
         { "outcome", NULL, MAVLINK_TYPE_UINT8_T, 0, 4, offsetof(mavlink_openmbot_post_t, outcome) }, \
         { "trigger", NULL, MAVLINK_TYPE_UINT8_T, 0, 5, offsetof(mavlink_openmbot_post_t, trigger) }, \
         { "flags", NULL, MAVLINK_TYPE_UINT8_T, 0, 6, offsetof(mavlink_openmbot_post_t, flags) }, \
         { "seq", NULL, MAVLINK_TYPE_UINT8_T, 0, 7, offsetof(mavlink_openmbot_post_t, seq) }, \
         { "count_ok", NULL, MAVLINK_TYPE_UINT8_T, 0, 8, offsetof(mavlink_openmbot_post_t, count_ok) }, \
         { "count_warn", NULL, MAVLINK_TYPE_UINT8_T, 0, 9, offsetof(mavlink_openmbot_post_t, count_warn) }, \
         { "count_fail", NULL, MAVLINK_TYPE_UINT8_T, 0, 10, offsetof(mavlink_openmbot_post_t, count_fail) }, \
         { "count_skipped", NULL, MAVLINK_TYPE_UINT8_T, 0, 11, offsetof(mavlink_openmbot_post_t, count_skipped) }, \
         { "results", NULL, MAVLINK_TYPE_UINT8_T, 16, 12, offsetof(mavlink_openmbot_post_t, results) }, \
         { "reasons", NULL, MAVLINK_TYPE_UINT8_T, 16, 28, offsetof(mavlink_openmbot_post_t, reasons) }, \
         } \
}
#else
#define MAVLINK_MESSAGE_INFO_OPENMBOT_POST { \
    "OPENMBOT_POST", \
    11, \
    {  { "time_boot_ms", NULL, MAVLINK_TYPE_UINT32_T, 0, 0, offsetof(mavlink_openmbot_post_t, time_boot_ms) }, \
         { "outcome", NULL, MAVLINK_TYPE_UINT8_T, 0, 4, offsetof(mavlink_openmbot_post_t, outcome) }, \
         { "trigger", NULL, MAVLINK_TYPE_UINT8_T, 0, 5, offsetof(mavlink_openmbot_post_t, trigger) }, \
         { "flags", NULL, MAVLINK_TYPE_UINT8_T, 0, 6, offsetof(mavlink_openmbot_post_t, flags) }, \
         { "seq", NULL, MAVLINK_TYPE_UINT8_T, 0, 7, offsetof(mavlink_openmbot_post_t, seq) }, \
         { "count_ok", NULL, MAVLINK_TYPE_UINT8_T, 0, 8, offsetof(mavlink_openmbot_post_t, count_ok) }, \
         { "count_warn", NULL, MAVLINK_TYPE_UINT8_T, 0, 9, offsetof(mavlink_openmbot_post_t, count_warn) }, \
         { "count_fail", NULL, MAVLINK_TYPE_UINT8_T, 0, 10, offsetof(mavlink_openmbot_post_t, count_fail) }, \
         { "count_skipped", NULL, MAVLINK_TYPE_UINT8_T, 0, 11, offsetof(mavlink_openmbot_post_t, count_skipped) }, \
         { "results", NULL, MAVLINK_TYPE_UINT8_T, 16, 12, offsetof(mavlink_openmbot_post_t, results) }, \
         { "reasons", NULL, MAVLINK_TYPE_UINT8_T, 16, 28, offsetof(mavlink_openmbot_post_t, reasons) }, \
         } \
}
#endif

/**
 * @brief Pack a openmbot_post message
 * @param system_id ID of this system
 * @param component_id ID of this component (e.g. 200 for IMU)
 * @param msg The MAVLink message to compress the data into
 *
 * @param time_boot_ms [ms] Robot clock of the last record update.
 * @param outcome  0 none, 1 ok, 2 warn, 3 fail.
 * @param trigger  0 power-on, 1 first boot after an install, 2 plain boot, 3 on demand.
 * @param flags  bit0 the motor twitch was part of the run, bit1 running (results still arriving).
 * @param seq  Runs since power-on.
 * @param count_ok  Checks with result ok.
 * @param count_warn  Checks with result warn.
 * @param count_fail  Checks with result fail.
 * @param count_skipped  Checks skipped.
 * @param results  Per check (cpu, i2c, imu, wifi, mavlink, shield, battery, sonar, color, lcd, leds, motor_left, motor_right, audio, 2 unused): 0 not run, 1 ok, 2 warn, 3 fail, 4 skipped.
 * @param reasons  Per check reason code: 0 none, 1 absent, 2 out of range, 3 wrong identity, 4 no movement, 5 wrong direction, 6 aborted, 7 busy, 8 prerequisite, 9 battery, 10 tilt, 11 moving, 12 switched off, 13 weak, 14 net displacement, 15 stale, 16 other.
 * @return length of the message in bytes (excluding serial stream start sign)
 */
static inline uint16_t mavlink_msg_openmbot_post_pack(uint8_t system_id, uint8_t component_id, mavlink_message_t* msg,
                               uint32_t time_boot_ms, uint8_t outcome, uint8_t trigger, uint8_t flags, uint8_t seq, uint8_t count_ok, uint8_t count_warn, uint8_t count_fail, uint8_t count_skipped, const uint8_t *results, const uint8_t *reasons)
{
#if MAVLINK_NEED_BYTE_SWAP || !MAVLINK_ALIGNED_FIELDS
    char buf[MAVLINK_MSG_ID_OPENMBOT_POST_LEN];
    _mav_put_uint32_t(buf, 0, time_boot_ms);
    _mav_put_uint8_t(buf, 4, outcome);
    _mav_put_uint8_t(buf, 5, trigger);
    _mav_put_uint8_t(buf, 6, flags);
    _mav_put_uint8_t(buf, 7, seq);
    _mav_put_uint8_t(buf, 8, count_ok);
    _mav_put_uint8_t(buf, 9, count_warn);
    _mav_put_uint8_t(buf, 10, count_fail);
    _mav_put_uint8_t(buf, 11, count_skipped);
    _mav_put_uint8_t_array(buf, 12, results, 16);
    _mav_put_uint8_t_array(buf, 28, reasons, 16);
        memcpy(_MAV_PAYLOAD_NON_CONST(msg), buf, MAVLINK_MSG_ID_OPENMBOT_POST_LEN);
#else
    mavlink_openmbot_post_t packet;
    packet.time_boot_ms = time_boot_ms;
    packet.outcome = outcome;
    packet.trigger = trigger;
    packet.flags = flags;
    packet.seq = seq;
    packet.count_ok = count_ok;
    packet.count_warn = count_warn;
    packet.count_fail = count_fail;
    packet.count_skipped = count_skipped;
    mav_array_memcpy(packet.results, results, sizeof(uint8_t)*16);
    mav_array_memcpy(packet.reasons, reasons, sizeof(uint8_t)*16);
        memcpy(_MAV_PAYLOAD_NON_CONST(msg), &packet, MAVLINK_MSG_ID_OPENMBOT_POST_LEN);
#endif

    msg->msgid = MAVLINK_MSG_ID_OPENMBOT_POST;
    return mavlink_finalize_message(msg, system_id, component_id, MAVLINK_MSG_ID_OPENMBOT_POST_MIN_LEN, MAVLINK_MSG_ID_OPENMBOT_POST_LEN, MAVLINK_MSG_ID_OPENMBOT_POST_CRC);
}

/**
 * @brief Pack a openmbot_post message
 * @param system_id ID of this system
 * @param component_id ID of this component (e.g. 200 for IMU)
 * @param status MAVLink status structure
 * @param msg The MAVLink message to compress the data into
 *
 * @param time_boot_ms [ms] Robot clock of the last record update.
 * @param outcome  0 none, 1 ok, 2 warn, 3 fail.
 * @param trigger  0 power-on, 1 first boot after an install, 2 plain boot, 3 on demand.
 * @param flags  bit0 the motor twitch was part of the run, bit1 running (results still arriving).
 * @param seq  Runs since power-on.
 * @param count_ok  Checks with result ok.
 * @param count_warn  Checks with result warn.
 * @param count_fail  Checks with result fail.
 * @param count_skipped  Checks skipped.
 * @param results  Per check (cpu, i2c, imu, wifi, mavlink, shield, battery, sonar, color, lcd, leds, motor_left, motor_right, audio, 2 unused): 0 not run, 1 ok, 2 warn, 3 fail, 4 skipped.
 * @param reasons  Per check reason code: 0 none, 1 absent, 2 out of range, 3 wrong identity, 4 no movement, 5 wrong direction, 6 aborted, 7 busy, 8 prerequisite, 9 battery, 10 tilt, 11 moving, 12 switched off, 13 weak, 14 net displacement, 15 stale, 16 other.
 * @return length of the message in bytes (excluding serial stream start sign)
 */
static inline uint16_t mavlink_msg_openmbot_post_pack_status(uint8_t system_id, uint8_t component_id, mavlink_status_t *_status, mavlink_message_t* msg,
                               uint32_t time_boot_ms, uint8_t outcome, uint8_t trigger, uint8_t flags, uint8_t seq, uint8_t count_ok, uint8_t count_warn, uint8_t count_fail, uint8_t count_skipped, const uint8_t *results, const uint8_t *reasons)
{
#if MAVLINK_NEED_BYTE_SWAP || !MAVLINK_ALIGNED_FIELDS
    char buf[MAVLINK_MSG_ID_OPENMBOT_POST_LEN];
    _mav_put_uint32_t(buf, 0, time_boot_ms);
    _mav_put_uint8_t(buf, 4, outcome);
    _mav_put_uint8_t(buf, 5, trigger);
    _mav_put_uint8_t(buf, 6, flags);
    _mav_put_uint8_t(buf, 7, seq);
    _mav_put_uint8_t(buf, 8, count_ok);
    _mav_put_uint8_t(buf, 9, count_warn);
    _mav_put_uint8_t(buf, 10, count_fail);
    _mav_put_uint8_t(buf, 11, count_skipped);
    _mav_put_uint8_t_array(buf, 12, results, 16);
    _mav_put_uint8_t_array(buf, 28, reasons, 16);
        memcpy(_MAV_PAYLOAD_NON_CONST(msg), buf, MAVLINK_MSG_ID_OPENMBOT_POST_LEN);
#else
    mavlink_openmbot_post_t packet;
    packet.time_boot_ms = time_boot_ms;
    packet.outcome = outcome;
    packet.trigger = trigger;
    packet.flags = flags;
    packet.seq = seq;
    packet.count_ok = count_ok;
    packet.count_warn = count_warn;
    packet.count_fail = count_fail;
    packet.count_skipped = count_skipped;
    mav_array_memcpy(packet.results, results, sizeof(uint8_t)*16);
    mav_array_memcpy(packet.reasons, reasons, sizeof(uint8_t)*16);
        memcpy(_MAV_PAYLOAD_NON_CONST(msg), &packet, MAVLINK_MSG_ID_OPENMBOT_POST_LEN);
#endif

    msg->msgid = MAVLINK_MSG_ID_OPENMBOT_POST;
#if MAVLINK_CRC_EXTRA
    return mavlink_finalize_message_buffer(msg, system_id, component_id, _status, MAVLINK_MSG_ID_OPENMBOT_POST_MIN_LEN, MAVLINK_MSG_ID_OPENMBOT_POST_LEN, MAVLINK_MSG_ID_OPENMBOT_POST_CRC);
#else
    return mavlink_finalize_message_buffer(msg, system_id, component_id, _status, MAVLINK_MSG_ID_OPENMBOT_POST_MIN_LEN, MAVLINK_MSG_ID_OPENMBOT_POST_LEN);
#endif
}

/**
 * @brief Pack a openmbot_post message on a channel
 * @param system_id ID of this system
 * @param component_id ID of this component (e.g. 200 for IMU)
 * @param chan The MAVLink channel this message will be sent over
 * @param msg The MAVLink message to compress the data into
 * @param time_boot_ms [ms] Robot clock of the last record update.
 * @param outcome  0 none, 1 ok, 2 warn, 3 fail.
 * @param trigger  0 power-on, 1 first boot after an install, 2 plain boot, 3 on demand.
 * @param flags  bit0 the motor twitch was part of the run, bit1 running (results still arriving).
 * @param seq  Runs since power-on.
 * @param count_ok  Checks with result ok.
 * @param count_warn  Checks with result warn.
 * @param count_fail  Checks with result fail.
 * @param count_skipped  Checks skipped.
 * @param results  Per check (cpu, i2c, imu, wifi, mavlink, shield, battery, sonar, color, lcd, leds, motor_left, motor_right, audio, 2 unused): 0 not run, 1 ok, 2 warn, 3 fail, 4 skipped.
 * @param reasons  Per check reason code: 0 none, 1 absent, 2 out of range, 3 wrong identity, 4 no movement, 5 wrong direction, 6 aborted, 7 busy, 8 prerequisite, 9 battery, 10 tilt, 11 moving, 12 switched off, 13 weak, 14 net displacement, 15 stale, 16 other.
 * @return length of the message in bytes (excluding serial stream start sign)
 */
static inline uint16_t mavlink_msg_openmbot_post_pack_chan(uint8_t system_id, uint8_t component_id, uint8_t chan,
                               mavlink_message_t* msg,
                                   uint32_t time_boot_ms,uint8_t outcome,uint8_t trigger,uint8_t flags,uint8_t seq,uint8_t count_ok,uint8_t count_warn,uint8_t count_fail,uint8_t count_skipped,const uint8_t *results,const uint8_t *reasons)
{
#if MAVLINK_NEED_BYTE_SWAP || !MAVLINK_ALIGNED_FIELDS
    char buf[MAVLINK_MSG_ID_OPENMBOT_POST_LEN];
    _mav_put_uint32_t(buf, 0, time_boot_ms);
    _mav_put_uint8_t(buf, 4, outcome);
    _mav_put_uint8_t(buf, 5, trigger);
    _mav_put_uint8_t(buf, 6, flags);
    _mav_put_uint8_t(buf, 7, seq);
    _mav_put_uint8_t(buf, 8, count_ok);
    _mav_put_uint8_t(buf, 9, count_warn);
    _mav_put_uint8_t(buf, 10, count_fail);
    _mav_put_uint8_t(buf, 11, count_skipped);
    _mav_put_uint8_t_array(buf, 12, results, 16);
    _mav_put_uint8_t_array(buf, 28, reasons, 16);
        memcpy(_MAV_PAYLOAD_NON_CONST(msg), buf, MAVLINK_MSG_ID_OPENMBOT_POST_LEN);
#else
    mavlink_openmbot_post_t packet;
    packet.time_boot_ms = time_boot_ms;
    packet.outcome = outcome;
    packet.trigger = trigger;
    packet.flags = flags;
    packet.seq = seq;
    packet.count_ok = count_ok;
    packet.count_warn = count_warn;
    packet.count_fail = count_fail;
    packet.count_skipped = count_skipped;
    mav_array_memcpy(packet.results, results, sizeof(uint8_t)*16);
    mav_array_memcpy(packet.reasons, reasons, sizeof(uint8_t)*16);
        memcpy(_MAV_PAYLOAD_NON_CONST(msg), &packet, MAVLINK_MSG_ID_OPENMBOT_POST_LEN);
#endif

    msg->msgid = MAVLINK_MSG_ID_OPENMBOT_POST;
    return mavlink_finalize_message_chan(msg, system_id, component_id, chan, MAVLINK_MSG_ID_OPENMBOT_POST_MIN_LEN, MAVLINK_MSG_ID_OPENMBOT_POST_LEN, MAVLINK_MSG_ID_OPENMBOT_POST_CRC);
}

/**
 * @brief Encode a openmbot_post struct
 *
 * @param system_id ID of this system
 * @param component_id ID of this component (e.g. 200 for IMU)
 * @param msg The MAVLink message to compress the data into
 * @param openmbot_post C-struct to read the message contents from
 */
static inline uint16_t mavlink_msg_openmbot_post_encode(uint8_t system_id, uint8_t component_id, mavlink_message_t* msg, const mavlink_openmbot_post_t* openmbot_post)
{
    return mavlink_msg_openmbot_post_pack(system_id, component_id, msg, openmbot_post->time_boot_ms, openmbot_post->outcome, openmbot_post->trigger, openmbot_post->flags, openmbot_post->seq, openmbot_post->count_ok, openmbot_post->count_warn, openmbot_post->count_fail, openmbot_post->count_skipped, openmbot_post->results, openmbot_post->reasons);
}

/**
 * @brief Encode a openmbot_post struct on a channel
 *
 * @param system_id ID of this system
 * @param component_id ID of this component (e.g. 200 for IMU)
 * @param chan The MAVLink channel this message will be sent over
 * @param msg The MAVLink message to compress the data into
 * @param openmbot_post C-struct to read the message contents from
 */
static inline uint16_t mavlink_msg_openmbot_post_encode_chan(uint8_t system_id, uint8_t component_id, uint8_t chan, mavlink_message_t* msg, const mavlink_openmbot_post_t* openmbot_post)
{
    return mavlink_msg_openmbot_post_pack_chan(system_id, component_id, chan, msg, openmbot_post->time_boot_ms, openmbot_post->outcome, openmbot_post->trigger, openmbot_post->flags, openmbot_post->seq, openmbot_post->count_ok, openmbot_post->count_warn, openmbot_post->count_fail, openmbot_post->count_skipped, openmbot_post->results, openmbot_post->reasons);
}

/**
 * @brief Encode a openmbot_post struct with provided status structure
 *
 * @param system_id ID of this system
 * @param component_id ID of this component (e.g. 200 for IMU)
 * @param status MAVLink status structure
 * @param msg The MAVLink message to compress the data into
 * @param openmbot_post C-struct to read the message contents from
 */
static inline uint16_t mavlink_msg_openmbot_post_encode_status(uint8_t system_id, uint8_t component_id, mavlink_status_t* _status, mavlink_message_t* msg, const mavlink_openmbot_post_t* openmbot_post)
{
    return mavlink_msg_openmbot_post_pack_status(system_id, component_id, _status, msg,  openmbot_post->time_boot_ms, openmbot_post->outcome, openmbot_post->trigger, openmbot_post->flags, openmbot_post->seq, openmbot_post->count_ok, openmbot_post->count_warn, openmbot_post->count_fail, openmbot_post->count_skipped, openmbot_post->results, openmbot_post->reasons);
}

/**
 * @brief Send a openmbot_post message
 * @param chan MAVLink channel to send the message
 *
 * @param time_boot_ms [ms] Robot clock of the last record update.
 * @param outcome  0 none, 1 ok, 2 warn, 3 fail.
 * @param trigger  0 power-on, 1 first boot after an install, 2 plain boot, 3 on demand.
 * @param flags  bit0 the motor twitch was part of the run, bit1 running (results still arriving).
 * @param seq  Runs since power-on.
 * @param count_ok  Checks with result ok.
 * @param count_warn  Checks with result warn.
 * @param count_fail  Checks with result fail.
 * @param count_skipped  Checks skipped.
 * @param results  Per check (cpu, i2c, imu, wifi, mavlink, shield, battery, sonar, color, lcd, leds, motor_left, motor_right, audio, 2 unused): 0 not run, 1 ok, 2 warn, 3 fail, 4 skipped.
 * @param reasons  Per check reason code: 0 none, 1 absent, 2 out of range, 3 wrong identity, 4 no movement, 5 wrong direction, 6 aborted, 7 busy, 8 prerequisite, 9 battery, 10 tilt, 11 moving, 12 switched off, 13 weak, 14 net displacement, 15 stale, 16 other.
 */
#ifdef MAVLINK_USE_CONVENIENCE_FUNCTIONS

static inline void mavlink_msg_openmbot_post_send(mavlink_channel_t chan, uint32_t time_boot_ms, uint8_t outcome, uint8_t trigger, uint8_t flags, uint8_t seq, uint8_t count_ok, uint8_t count_warn, uint8_t count_fail, uint8_t count_skipped, const uint8_t *results, const uint8_t *reasons)
{
#if MAVLINK_NEED_BYTE_SWAP || !MAVLINK_ALIGNED_FIELDS
    char buf[MAVLINK_MSG_ID_OPENMBOT_POST_LEN];
    _mav_put_uint32_t(buf, 0, time_boot_ms);
    _mav_put_uint8_t(buf, 4, outcome);
    _mav_put_uint8_t(buf, 5, trigger);
    _mav_put_uint8_t(buf, 6, flags);
    _mav_put_uint8_t(buf, 7, seq);
    _mav_put_uint8_t(buf, 8, count_ok);
    _mav_put_uint8_t(buf, 9, count_warn);
    _mav_put_uint8_t(buf, 10, count_fail);
    _mav_put_uint8_t(buf, 11, count_skipped);
    _mav_put_uint8_t_array(buf, 12, results, 16);
    _mav_put_uint8_t_array(buf, 28, reasons, 16);
    _mav_finalize_message_chan_send(chan, MAVLINK_MSG_ID_OPENMBOT_POST, buf, MAVLINK_MSG_ID_OPENMBOT_POST_MIN_LEN, MAVLINK_MSG_ID_OPENMBOT_POST_LEN, MAVLINK_MSG_ID_OPENMBOT_POST_CRC);
#else
    mavlink_openmbot_post_t packet;
    packet.time_boot_ms = time_boot_ms;
    packet.outcome = outcome;
    packet.trigger = trigger;
    packet.flags = flags;
    packet.seq = seq;
    packet.count_ok = count_ok;
    packet.count_warn = count_warn;
    packet.count_fail = count_fail;
    packet.count_skipped = count_skipped;
    mav_array_memcpy(packet.results, results, sizeof(uint8_t)*16);
    mav_array_memcpy(packet.reasons, reasons, sizeof(uint8_t)*16);
    _mav_finalize_message_chan_send(chan, MAVLINK_MSG_ID_OPENMBOT_POST, (const char *)&packet, MAVLINK_MSG_ID_OPENMBOT_POST_MIN_LEN, MAVLINK_MSG_ID_OPENMBOT_POST_LEN, MAVLINK_MSG_ID_OPENMBOT_POST_CRC);
#endif
}

/**
 * @brief Send a openmbot_post message
 * @param chan MAVLink channel to send the message
 * @param struct The MAVLink struct to serialize
 */
static inline void mavlink_msg_openmbot_post_send_struct(mavlink_channel_t chan, const mavlink_openmbot_post_t* openmbot_post)
{
#if MAVLINK_NEED_BYTE_SWAP || !MAVLINK_ALIGNED_FIELDS
    mavlink_msg_openmbot_post_send(chan, openmbot_post->time_boot_ms, openmbot_post->outcome, openmbot_post->trigger, openmbot_post->flags, openmbot_post->seq, openmbot_post->count_ok, openmbot_post->count_warn, openmbot_post->count_fail, openmbot_post->count_skipped, openmbot_post->results, openmbot_post->reasons);
#else
    _mav_finalize_message_chan_send(chan, MAVLINK_MSG_ID_OPENMBOT_POST, (const char *)openmbot_post, MAVLINK_MSG_ID_OPENMBOT_POST_MIN_LEN, MAVLINK_MSG_ID_OPENMBOT_POST_LEN, MAVLINK_MSG_ID_OPENMBOT_POST_CRC);
#endif
}

#if MAVLINK_MSG_ID_OPENMBOT_POST_LEN <= MAVLINK_MAX_PAYLOAD_LEN
/*
  This variant of _send() can be used to save stack space by reusing
  memory from the receive buffer.  The caller provides a
  mavlink_message_t which is the size of a full mavlink message. This
  is usually the receive buffer for the channel, and allows a reply to an
  incoming message with minimum stack space usage.
 */
static inline void mavlink_msg_openmbot_post_send_buf(mavlink_message_t *msgbuf, mavlink_channel_t chan,  uint32_t time_boot_ms, uint8_t outcome, uint8_t trigger, uint8_t flags, uint8_t seq, uint8_t count_ok, uint8_t count_warn, uint8_t count_fail, uint8_t count_skipped, const uint8_t *results, const uint8_t *reasons)
{
#if MAVLINK_NEED_BYTE_SWAP || !MAVLINK_ALIGNED_FIELDS
    char *buf = (char *)msgbuf;
    _mav_put_uint32_t(buf, 0, time_boot_ms);
    _mav_put_uint8_t(buf, 4, outcome);
    _mav_put_uint8_t(buf, 5, trigger);
    _mav_put_uint8_t(buf, 6, flags);
    _mav_put_uint8_t(buf, 7, seq);
    _mav_put_uint8_t(buf, 8, count_ok);
    _mav_put_uint8_t(buf, 9, count_warn);
    _mav_put_uint8_t(buf, 10, count_fail);
    _mav_put_uint8_t(buf, 11, count_skipped);
    _mav_put_uint8_t_array(buf, 12, results, 16);
    _mav_put_uint8_t_array(buf, 28, reasons, 16);
    _mav_finalize_message_chan_send(chan, MAVLINK_MSG_ID_OPENMBOT_POST, buf, MAVLINK_MSG_ID_OPENMBOT_POST_MIN_LEN, MAVLINK_MSG_ID_OPENMBOT_POST_LEN, MAVLINK_MSG_ID_OPENMBOT_POST_CRC);
#else
    mavlink_openmbot_post_t *packet = (mavlink_openmbot_post_t *)msgbuf;
    packet->time_boot_ms = time_boot_ms;
    packet->outcome = outcome;
    packet->trigger = trigger;
    packet->flags = flags;
    packet->seq = seq;
    packet->count_ok = count_ok;
    packet->count_warn = count_warn;
    packet->count_fail = count_fail;
    packet->count_skipped = count_skipped;
    mav_array_memcpy(packet->results, results, sizeof(uint8_t)*16);
    mav_array_memcpy(packet->reasons, reasons, sizeof(uint8_t)*16);
    _mav_finalize_message_chan_send(chan, MAVLINK_MSG_ID_OPENMBOT_POST, (const char *)packet, MAVLINK_MSG_ID_OPENMBOT_POST_MIN_LEN, MAVLINK_MSG_ID_OPENMBOT_POST_LEN, MAVLINK_MSG_ID_OPENMBOT_POST_CRC);
#endif
}
#endif

#endif

// MESSAGE OPENMBOT_POST UNPACKING


/**
 * @brief Get field time_boot_ms from openmbot_post message
 *
 * @return [ms] Robot clock of the last record update.
 */
static inline uint32_t mavlink_msg_openmbot_post_get_time_boot_ms(const mavlink_message_t* msg)
{
    return _MAV_RETURN_uint32_t(msg,  0);
}

/**
 * @brief Get field outcome from openmbot_post message
 *
 * @return  0 none, 1 ok, 2 warn, 3 fail.
 */
static inline uint8_t mavlink_msg_openmbot_post_get_outcome(const mavlink_message_t* msg)
{
    return _MAV_RETURN_uint8_t(msg,  4);
}

/**
 * @brief Get field trigger from openmbot_post message
 *
 * @return  0 power-on, 1 first boot after an install, 2 plain boot, 3 on demand.
 */
static inline uint8_t mavlink_msg_openmbot_post_get_trigger(const mavlink_message_t* msg)
{
    return _MAV_RETURN_uint8_t(msg,  5);
}

/**
 * @brief Get field flags from openmbot_post message
 *
 * @return  bit0 the motor twitch was part of the run, bit1 running (results still arriving).
 */
static inline uint8_t mavlink_msg_openmbot_post_get_flags(const mavlink_message_t* msg)
{
    return _MAV_RETURN_uint8_t(msg,  6);
}

/**
 * @brief Get field seq from openmbot_post message
 *
 * @return  Runs since power-on.
 */
static inline uint8_t mavlink_msg_openmbot_post_get_seq(const mavlink_message_t* msg)
{
    return _MAV_RETURN_uint8_t(msg,  7);
}

/**
 * @brief Get field count_ok from openmbot_post message
 *
 * @return  Checks with result ok.
 */
static inline uint8_t mavlink_msg_openmbot_post_get_count_ok(const mavlink_message_t* msg)
{
    return _MAV_RETURN_uint8_t(msg,  8);
}

/**
 * @brief Get field count_warn from openmbot_post message
 *
 * @return  Checks with result warn.
 */
static inline uint8_t mavlink_msg_openmbot_post_get_count_warn(const mavlink_message_t* msg)
{
    return _MAV_RETURN_uint8_t(msg,  9);
}

/**
 * @brief Get field count_fail from openmbot_post message
 *
 * @return  Checks with result fail.
 */
static inline uint8_t mavlink_msg_openmbot_post_get_count_fail(const mavlink_message_t* msg)
{
    return _MAV_RETURN_uint8_t(msg,  10);
}

/**
 * @brief Get field count_skipped from openmbot_post message
 *
 * @return  Checks skipped.
 */
static inline uint8_t mavlink_msg_openmbot_post_get_count_skipped(const mavlink_message_t* msg)
{
    return _MAV_RETURN_uint8_t(msg,  11);
}

/**
 * @brief Get field results from openmbot_post message
 *
 * @return  Per check (cpu, i2c, imu, wifi, mavlink, shield, battery, sonar, color, lcd, leds, motor_left, motor_right, audio, 2 unused): 0 not run, 1 ok, 2 warn, 3 fail, 4 skipped.
 */
static inline uint16_t mavlink_msg_openmbot_post_get_results(const mavlink_message_t* msg, uint8_t *results)
{
    return _MAV_RETURN_uint8_t_array(msg, results, 16,  12);
}

/**
 * @brief Get field reasons from openmbot_post message
 *
 * @return  Per check reason code: 0 none, 1 absent, 2 out of range, 3 wrong identity, 4 no movement, 5 wrong direction, 6 aborted, 7 busy, 8 prerequisite, 9 battery, 10 tilt, 11 moving, 12 switched off, 13 weak, 14 net displacement, 15 stale, 16 other.
 */
static inline uint16_t mavlink_msg_openmbot_post_get_reasons(const mavlink_message_t* msg, uint8_t *reasons)
{
    return _MAV_RETURN_uint8_t_array(msg, reasons, 16,  28);
}

/**
 * @brief Decode a openmbot_post message into a struct
 *
 * @param msg The message to decode
 * @param openmbot_post C-struct to decode the message contents into
 */
static inline void mavlink_msg_openmbot_post_decode(const mavlink_message_t* msg, mavlink_openmbot_post_t* openmbot_post)
{
#if MAVLINK_NEED_BYTE_SWAP || !MAVLINK_ALIGNED_FIELDS
    openmbot_post->time_boot_ms = mavlink_msg_openmbot_post_get_time_boot_ms(msg);
    openmbot_post->outcome = mavlink_msg_openmbot_post_get_outcome(msg);
    openmbot_post->trigger = mavlink_msg_openmbot_post_get_trigger(msg);
    openmbot_post->flags = mavlink_msg_openmbot_post_get_flags(msg);
    openmbot_post->seq = mavlink_msg_openmbot_post_get_seq(msg);
    openmbot_post->count_ok = mavlink_msg_openmbot_post_get_count_ok(msg);
    openmbot_post->count_warn = mavlink_msg_openmbot_post_get_count_warn(msg);
    openmbot_post->count_fail = mavlink_msg_openmbot_post_get_count_fail(msg);
    openmbot_post->count_skipped = mavlink_msg_openmbot_post_get_count_skipped(msg);
    mavlink_msg_openmbot_post_get_results(msg, openmbot_post->results);
    mavlink_msg_openmbot_post_get_reasons(msg, openmbot_post->reasons);
#else
        uint8_t len = msg->len < MAVLINK_MSG_ID_OPENMBOT_POST_LEN? msg->len : MAVLINK_MSG_ID_OPENMBOT_POST_LEN;
        memset(openmbot_post, 0, MAVLINK_MSG_ID_OPENMBOT_POST_LEN);
    memcpy(openmbot_post, _MAV_PAYLOAD(msg), len);
#endif
}
