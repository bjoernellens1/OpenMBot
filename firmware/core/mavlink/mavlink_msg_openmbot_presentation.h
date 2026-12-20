#pragma once
// MESSAGE OPENMBOT_PRESENTATION PACKING

#include <stdint.h>

#define MAVLINK_MSG_ID_OPENMBOT_PRESENTATION 42001


typedef struct __mavlink_openmbot_presentation_t {
 uint32_t time_boot_ms; /*< [ms] Robot clock (esp_timer) of the newest change.*/
 uint32_t screen_counter; /*<  Screen redraws since boot.*/
 uint32_t sound_counter; /*<  Sounds started since boot (tone, PCM play, speech stream).*/
 uint16_t screen_tag; /*<  16-bit content tag of the last redraw (hash of the mode word).*/
 uint16_t sound_a; /*<  Last tone: Hz; 0 for PCM and streams.*/
 uint16_t sound_b; /*< [ms] Last tone: duration; 0 for PCM and streams.*/
 uint8_t led_rgb[15]; /*<  LED 1..5 R,G,B of the last accepted frame, before the global brightness.*/
 uint8_t eyes[8]; /*<  Eye segment levels 0..100 (module scale).*/
 uint8_t quad_light; /*<  Last colour-sensor light mode written, 255 = none yet.*/
 uint8_t brightness; /*<  LED global brightness 0..100.*/
 uint8_t sound_kind; /*<  0 none, 1 tone, 2 PCM play, 3 speech stream.*/
 uint8_t flags; /*<  bit0 LED frame known, bit1 eyes known.*/
} mavlink_openmbot_presentation_t;

#define MAVLINK_MSG_ID_OPENMBOT_PRESENTATION_LEN 45
#define MAVLINK_MSG_ID_OPENMBOT_PRESENTATION_MIN_LEN 45
#define MAVLINK_MSG_ID_42001_LEN 45
#define MAVLINK_MSG_ID_42001_MIN_LEN 45

#define MAVLINK_MSG_ID_OPENMBOT_PRESENTATION_CRC 7
#define MAVLINK_MSG_ID_42001_CRC 7

#define MAVLINK_MSG_OPENMBOT_PRESENTATION_FIELD_LED_RGB_LEN 15
#define MAVLINK_MSG_OPENMBOT_PRESENTATION_FIELD_EYES_LEN 8

#if MAVLINK_COMMAND_24BIT
#define MAVLINK_MESSAGE_INFO_OPENMBOT_PRESENTATION { \
    42001, \
    "OPENMBOT_PRESENTATION", \
    12, \
    {  { "time_boot_ms", NULL, MAVLINK_TYPE_UINT32_T, 0, 0, offsetof(mavlink_openmbot_presentation_t, time_boot_ms) }, \
         { "screen_counter", NULL, MAVLINK_TYPE_UINT32_T, 0, 4, offsetof(mavlink_openmbot_presentation_t, screen_counter) }, \
         { "sound_counter", NULL, MAVLINK_TYPE_UINT32_T, 0, 8, offsetof(mavlink_openmbot_presentation_t, sound_counter) }, \
         { "screen_tag", NULL, MAVLINK_TYPE_UINT16_T, 0, 12, offsetof(mavlink_openmbot_presentation_t, screen_tag) }, \
         { "sound_a", NULL, MAVLINK_TYPE_UINT16_T, 0, 14, offsetof(mavlink_openmbot_presentation_t, sound_a) }, \
         { "sound_b", NULL, MAVLINK_TYPE_UINT16_T, 0, 16, offsetof(mavlink_openmbot_presentation_t, sound_b) }, \
         { "led_rgb", NULL, MAVLINK_TYPE_UINT8_T, 15, 18, offsetof(mavlink_openmbot_presentation_t, led_rgb) }, \
         { "eyes", NULL, MAVLINK_TYPE_UINT8_T, 8, 33, offsetof(mavlink_openmbot_presentation_t, eyes) }, \
         { "quad_light", NULL, MAVLINK_TYPE_UINT8_T, 0, 41, offsetof(mavlink_openmbot_presentation_t, quad_light) }, \
         { "brightness", NULL, MAVLINK_TYPE_UINT8_T, 0, 42, offsetof(mavlink_openmbot_presentation_t, brightness) }, \
         { "sound_kind", NULL, MAVLINK_TYPE_UINT8_T, 0, 43, offsetof(mavlink_openmbot_presentation_t, sound_kind) }, \
         { "flags", NULL, MAVLINK_TYPE_UINT8_T, 0, 44, offsetof(mavlink_openmbot_presentation_t, flags) }, \
         } \
}
#else
#define MAVLINK_MESSAGE_INFO_OPENMBOT_PRESENTATION { \
    "OPENMBOT_PRESENTATION", \
    12, \
    {  { "time_boot_ms", NULL, MAVLINK_TYPE_UINT32_T, 0, 0, offsetof(mavlink_openmbot_presentation_t, time_boot_ms) }, \
         { "screen_counter", NULL, MAVLINK_TYPE_UINT32_T, 0, 4, offsetof(mavlink_openmbot_presentation_t, screen_counter) }, \
         { "sound_counter", NULL, MAVLINK_TYPE_UINT32_T, 0, 8, offsetof(mavlink_openmbot_presentation_t, sound_counter) }, \
         { "screen_tag", NULL, MAVLINK_TYPE_UINT16_T, 0, 12, offsetof(mavlink_openmbot_presentation_t, screen_tag) }, \
         { "sound_a", NULL, MAVLINK_TYPE_UINT16_T, 0, 14, offsetof(mavlink_openmbot_presentation_t, sound_a) }, \
         { "sound_b", NULL, MAVLINK_TYPE_UINT16_T, 0, 16, offsetof(mavlink_openmbot_presentation_t, sound_b) }, \
         { "led_rgb", NULL, MAVLINK_TYPE_UINT8_T, 15, 18, offsetof(mavlink_openmbot_presentation_t, led_rgb) }, \
         { "eyes", NULL, MAVLINK_TYPE_UINT8_T, 8, 33, offsetof(mavlink_openmbot_presentation_t, eyes) }, \
         { "quad_light", NULL, MAVLINK_TYPE_UINT8_T, 0, 41, offsetof(mavlink_openmbot_presentation_t, quad_light) }, \
         { "brightness", NULL, MAVLINK_TYPE_UINT8_T, 0, 42, offsetof(mavlink_openmbot_presentation_t, brightness) }, \
         { "sound_kind", NULL, MAVLINK_TYPE_UINT8_T, 0, 43, offsetof(mavlink_openmbot_presentation_t, sound_kind) }, \
         { "flags", NULL, MAVLINK_TYPE_UINT8_T, 0, 44, offsetof(mavlink_openmbot_presentation_t, flags) }, \
         } \
}
#endif

/**
 * @brief Pack a openmbot_presentation message
 * @param system_id ID of this system
 * @param component_id ID of this component (e.g. 200 for IMU)
 * @param msg The MAVLink message to compress the data into
 *
 * @param time_boot_ms [ms] Robot clock (esp_timer) of the newest change.
 * @param screen_counter  Screen redraws since boot.
 * @param sound_counter  Sounds started since boot (tone, PCM play, speech stream).
 * @param screen_tag  16-bit content tag of the last redraw (hash of the mode word).
 * @param sound_a  Last tone: Hz; 0 for PCM and streams.
 * @param sound_b [ms] Last tone: duration; 0 for PCM and streams.
 * @param led_rgb  LED 1..5 R,G,B of the last accepted frame, before the global brightness.
 * @param eyes  Eye segment levels 0..100 (module scale).
 * @param quad_light  Last colour-sensor light mode written, 255 = none yet.
 * @param brightness  LED global brightness 0..100.
 * @param sound_kind  0 none, 1 tone, 2 PCM play, 3 speech stream.
 * @param flags  bit0 LED frame known, bit1 eyes known.
 * @return length of the message in bytes (excluding serial stream start sign)
 */
static inline uint16_t mavlink_msg_openmbot_presentation_pack(uint8_t system_id, uint8_t component_id, mavlink_message_t* msg,
                               uint32_t time_boot_ms, uint32_t screen_counter, uint32_t sound_counter, uint16_t screen_tag, uint16_t sound_a, uint16_t sound_b, const uint8_t *led_rgb, const uint8_t *eyes, uint8_t quad_light, uint8_t brightness, uint8_t sound_kind, uint8_t flags)
{
#if MAVLINK_NEED_BYTE_SWAP || !MAVLINK_ALIGNED_FIELDS
    char buf[MAVLINK_MSG_ID_OPENMBOT_PRESENTATION_LEN];
    _mav_put_uint32_t(buf, 0, time_boot_ms);
    _mav_put_uint32_t(buf, 4, screen_counter);
    _mav_put_uint32_t(buf, 8, sound_counter);
    _mav_put_uint16_t(buf, 12, screen_tag);
    _mav_put_uint16_t(buf, 14, sound_a);
    _mav_put_uint16_t(buf, 16, sound_b);
    _mav_put_uint8_t(buf, 41, quad_light);
    _mav_put_uint8_t(buf, 42, brightness);
    _mav_put_uint8_t(buf, 43, sound_kind);
    _mav_put_uint8_t(buf, 44, flags);
    _mav_put_uint8_t_array(buf, 18, led_rgb, 15);
    _mav_put_uint8_t_array(buf, 33, eyes, 8);
        memcpy(_MAV_PAYLOAD_NON_CONST(msg), buf, MAVLINK_MSG_ID_OPENMBOT_PRESENTATION_LEN);
#else
    mavlink_openmbot_presentation_t packet;
    packet.time_boot_ms = time_boot_ms;
    packet.screen_counter = screen_counter;
    packet.sound_counter = sound_counter;
    packet.screen_tag = screen_tag;
    packet.sound_a = sound_a;
    packet.sound_b = sound_b;
    packet.quad_light = quad_light;
    packet.brightness = brightness;
    packet.sound_kind = sound_kind;
    packet.flags = flags;
    mav_array_memcpy(packet.led_rgb, led_rgb, sizeof(uint8_t)*15);
    mav_array_memcpy(packet.eyes, eyes, sizeof(uint8_t)*8);
        memcpy(_MAV_PAYLOAD_NON_CONST(msg), &packet, MAVLINK_MSG_ID_OPENMBOT_PRESENTATION_LEN);
#endif

    msg->msgid = MAVLINK_MSG_ID_OPENMBOT_PRESENTATION;
    return mavlink_finalize_message(msg, system_id, component_id, MAVLINK_MSG_ID_OPENMBOT_PRESENTATION_MIN_LEN, MAVLINK_MSG_ID_OPENMBOT_PRESENTATION_LEN, MAVLINK_MSG_ID_OPENMBOT_PRESENTATION_CRC);
}

/**
 * @brief Pack a openmbot_presentation message
 * @param system_id ID of this system
 * @param component_id ID of this component (e.g. 200 for IMU)
 * @param status MAVLink status structure
 * @param msg The MAVLink message to compress the data into
 *
 * @param time_boot_ms [ms] Robot clock (esp_timer) of the newest change.
 * @param screen_counter  Screen redraws since boot.
 * @param sound_counter  Sounds started since boot (tone, PCM play, speech stream).
 * @param screen_tag  16-bit content tag of the last redraw (hash of the mode word).
 * @param sound_a  Last tone: Hz; 0 for PCM and streams.
 * @param sound_b [ms] Last tone: duration; 0 for PCM and streams.
 * @param led_rgb  LED 1..5 R,G,B of the last accepted frame, before the global brightness.
 * @param eyes  Eye segment levels 0..100 (module scale).
 * @param quad_light  Last colour-sensor light mode written, 255 = none yet.
 * @param brightness  LED global brightness 0..100.
 * @param sound_kind  0 none, 1 tone, 2 PCM play, 3 speech stream.
 * @param flags  bit0 LED frame known, bit1 eyes known.
 * @return length of the message in bytes (excluding serial stream start sign)
 */
static inline uint16_t mavlink_msg_openmbot_presentation_pack_status(uint8_t system_id, uint8_t component_id, mavlink_status_t *_status, mavlink_message_t* msg,
                               uint32_t time_boot_ms, uint32_t screen_counter, uint32_t sound_counter, uint16_t screen_tag, uint16_t sound_a, uint16_t sound_b, const uint8_t *led_rgb, const uint8_t *eyes, uint8_t quad_light, uint8_t brightness, uint8_t sound_kind, uint8_t flags)
{
#if MAVLINK_NEED_BYTE_SWAP || !MAVLINK_ALIGNED_FIELDS
    char buf[MAVLINK_MSG_ID_OPENMBOT_PRESENTATION_LEN];
    _mav_put_uint32_t(buf, 0, time_boot_ms);
    _mav_put_uint32_t(buf, 4, screen_counter);
    _mav_put_uint32_t(buf, 8, sound_counter);
    _mav_put_uint16_t(buf, 12, screen_tag);
    _mav_put_uint16_t(buf, 14, sound_a);
    _mav_put_uint16_t(buf, 16, sound_b);
    _mav_put_uint8_t(buf, 41, quad_light);
    _mav_put_uint8_t(buf, 42, brightness);
    _mav_put_uint8_t(buf, 43, sound_kind);
    _mav_put_uint8_t(buf, 44, flags);
    _mav_put_uint8_t_array(buf, 18, led_rgb, 15);
    _mav_put_uint8_t_array(buf, 33, eyes, 8);
        memcpy(_MAV_PAYLOAD_NON_CONST(msg), buf, MAVLINK_MSG_ID_OPENMBOT_PRESENTATION_LEN);
#else
    mavlink_openmbot_presentation_t packet;
    packet.time_boot_ms = time_boot_ms;
    packet.screen_counter = screen_counter;
    packet.sound_counter = sound_counter;
    packet.screen_tag = screen_tag;
    packet.sound_a = sound_a;
    packet.sound_b = sound_b;
    packet.quad_light = quad_light;
    packet.brightness = brightness;
    packet.sound_kind = sound_kind;
    packet.flags = flags;
    mav_array_memcpy(packet.led_rgb, led_rgb, sizeof(uint8_t)*15);
    mav_array_memcpy(packet.eyes, eyes, sizeof(uint8_t)*8);
        memcpy(_MAV_PAYLOAD_NON_CONST(msg), &packet, MAVLINK_MSG_ID_OPENMBOT_PRESENTATION_LEN);
#endif

    msg->msgid = MAVLINK_MSG_ID_OPENMBOT_PRESENTATION;
#if MAVLINK_CRC_EXTRA
    return mavlink_finalize_message_buffer(msg, system_id, component_id, _status, MAVLINK_MSG_ID_OPENMBOT_PRESENTATION_MIN_LEN, MAVLINK_MSG_ID_OPENMBOT_PRESENTATION_LEN, MAVLINK_MSG_ID_OPENMBOT_PRESENTATION_CRC);
#else
    return mavlink_finalize_message_buffer(msg, system_id, component_id, _status, MAVLINK_MSG_ID_OPENMBOT_PRESENTATION_MIN_LEN, MAVLINK_MSG_ID_OPENMBOT_PRESENTATION_LEN);
#endif
}

/**
 * @brief Pack a openmbot_presentation message on a channel
 * @param system_id ID of this system
 * @param component_id ID of this component (e.g. 200 for IMU)
 * @param chan The MAVLink channel this message will be sent over
 * @param msg The MAVLink message to compress the data into
 * @param time_boot_ms [ms] Robot clock (esp_timer) of the newest change.
 * @param screen_counter  Screen redraws since boot.
 * @param sound_counter  Sounds started since boot (tone, PCM play, speech stream).
 * @param screen_tag  16-bit content tag of the last redraw (hash of the mode word).
 * @param sound_a  Last tone: Hz; 0 for PCM and streams.
 * @param sound_b [ms] Last tone: duration; 0 for PCM and streams.
 * @param led_rgb  LED 1..5 R,G,B of the last accepted frame, before the global brightness.
 * @param eyes  Eye segment levels 0..100 (module scale).
 * @param quad_light  Last colour-sensor light mode written, 255 = none yet.
 * @param brightness  LED global brightness 0..100.
 * @param sound_kind  0 none, 1 tone, 2 PCM play, 3 speech stream.
 * @param flags  bit0 LED frame known, bit1 eyes known.
 * @return length of the message in bytes (excluding serial stream start sign)
 */
static inline uint16_t mavlink_msg_openmbot_presentation_pack_chan(uint8_t system_id, uint8_t component_id, uint8_t chan,
                               mavlink_message_t* msg,
                                   uint32_t time_boot_ms,uint32_t screen_counter,uint32_t sound_counter,uint16_t screen_tag,uint16_t sound_a,uint16_t sound_b,const uint8_t *led_rgb,const uint8_t *eyes,uint8_t quad_light,uint8_t brightness,uint8_t sound_kind,uint8_t flags)
{
#if MAVLINK_NEED_BYTE_SWAP || !MAVLINK_ALIGNED_FIELDS
    char buf[MAVLINK_MSG_ID_OPENMBOT_PRESENTATION_LEN];
    _mav_put_uint32_t(buf, 0, time_boot_ms);
    _mav_put_uint32_t(buf, 4, screen_counter);
    _mav_put_uint32_t(buf, 8, sound_counter);
    _mav_put_uint16_t(buf, 12, screen_tag);
    _mav_put_uint16_t(buf, 14, sound_a);
    _mav_put_uint16_t(buf, 16, sound_b);
    _mav_put_uint8_t(buf, 41, quad_light);
    _mav_put_uint8_t(buf, 42, brightness);
    _mav_put_uint8_t(buf, 43, sound_kind);
    _mav_put_uint8_t(buf, 44, flags);
    _mav_put_uint8_t_array(buf, 18, led_rgb, 15);
    _mav_put_uint8_t_array(buf, 33, eyes, 8);
        memcpy(_MAV_PAYLOAD_NON_CONST(msg), buf, MAVLINK_MSG_ID_OPENMBOT_PRESENTATION_LEN);
#else
    mavlink_openmbot_presentation_t packet;
    packet.time_boot_ms = time_boot_ms;
    packet.screen_counter = screen_counter;
    packet.sound_counter = sound_counter;
    packet.screen_tag = screen_tag;
    packet.sound_a = sound_a;
    packet.sound_b = sound_b;
    packet.quad_light = quad_light;
    packet.brightness = brightness;
    packet.sound_kind = sound_kind;
    packet.flags = flags;
    mav_array_memcpy(packet.led_rgb, led_rgb, sizeof(uint8_t)*15);
    mav_array_memcpy(packet.eyes, eyes, sizeof(uint8_t)*8);
        memcpy(_MAV_PAYLOAD_NON_CONST(msg), &packet, MAVLINK_MSG_ID_OPENMBOT_PRESENTATION_LEN);
#endif

    msg->msgid = MAVLINK_MSG_ID_OPENMBOT_PRESENTATION;
    return mavlink_finalize_message_chan(msg, system_id, component_id, chan, MAVLINK_MSG_ID_OPENMBOT_PRESENTATION_MIN_LEN, MAVLINK_MSG_ID_OPENMBOT_PRESENTATION_LEN, MAVLINK_MSG_ID_OPENMBOT_PRESENTATION_CRC);
}

/**
 * @brief Encode a openmbot_presentation struct
 *
 * @param system_id ID of this system
 * @param component_id ID of this component (e.g. 200 for IMU)
 * @param msg The MAVLink message to compress the data into
 * @param openmbot_presentation C-struct to read the message contents from
 */
static inline uint16_t mavlink_msg_openmbot_presentation_encode(uint8_t system_id, uint8_t component_id, mavlink_message_t* msg, const mavlink_openmbot_presentation_t* openmbot_presentation)
{
    return mavlink_msg_openmbot_presentation_pack(system_id, component_id, msg, openmbot_presentation->time_boot_ms, openmbot_presentation->screen_counter, openmbot_presentation->sound_counter, openmbot_presentation->screen_tag, openmbot_presentation->sound_a, openmbot_presentation->sound_b, openmbot_presentation->led_rgb, openmbot_presentation->eyes, openmbot_presentation->quad_light, openmbot_presentation->brightness, openmbot_presentation->sound_kind, openmbot_presentation->flags);
}

/**
 * @brief Encode a openmbot_presentation struct on a channel
 *
 * @param system_id ID of this system
 * @param component_id ID of this component (e.g. 200 for IMU)
 * @param chan The MAVLink channel this message will be sent over
 * @param msg The MAVLink message to compress the data into
 * @param openmbot_presentation C-struct to read the message contents from
 */
static inline uint16_t mavlink_msg_openmbot_presentation_encode_chan(uint8_t system_id, uint8_t component_id, uint8_t chan, mavlink_message_t* msg, const mavlink_openmbot_presentation_t* openmbot_presentation)
{
    return mavlink_msg_openmbot_presentation_pack_chan(system_id, component_id, chan, msg, openmbot_presentation->time_boot_ms, openmbot_presentation->screen_counter, openmbot_presentation->sound_counter, openmbot_presentation->screen_tag, openmbot_presentation->sound_a, openmbot_presentation->sound_b, openmbot_presentation->led_rgb, openmbot_presentation->eyes, openmbot_presentation->quad_light, openmbot_presentation->brightness, openmbot_presentation->sound_kind, openmbot_presentation->flags);
}

/**
 * @brief Encode a openmbot_presentation struct with provided status structure
 *
 * @param system_id ID of this system
 * @param component_id ID of this component (e.g. 200 for IMU)
 * @param status MAVLink status structure
 * @param msg The MAVLink message to compress the data into
 * @param openmbot_presentation C-struct to read the message contents from
 */
static inline uint16_t mavlink_msg_openmbot_presentation_encode_status(uint8_t system_id, uint8_t component_id, mavlink_status_t* _status, mavlink_message_t* msg, const mavlink_openmbot_presentation_t* openmbot_presentation)
{
    return mavlink_msg_openmbot_presentation_pack_status(system_id, component_id, _status, msg,  openmbot_presentation->time_boot_ms, openmbot_presentation->screen_counter, openmbot_presentation->sound_counter, openmbot_presentation->screen_tag, openmbot_presentation->sound_a, openmbot_presentation->sound_b, openmbot_presentation->led_rgb, openmbot_presentation->eyes, openmbot_presentation->quad_light, openmbot_presentation->brightness, openmbot_presentation->sound_kind, openmbot_presentation->flags);
}

/**
 * @brief Send a openmbot_presentation message
 * @param chan MAVLink channel to send the message
 *
 * @param time_boot_ms [ms] Robot clock (esp_timer) of the newest change.
 * @param screen_counter  Screen redraws since boot.
 * @param sound_counter  Sounds started since boot (tone, PCM play, speech stream).
 * @param screen_tag  16-bit content tag of the last redraw (hash of the mode word).
 * @param sound_a  Last tone: Hz; 0 for PCM and streams.
 * @param sound_b [ms] Last tone: duration; 0 for PCM and streams.
 * @param led_rgb  LED 1..5 R,G,B of the last accepted frame, before the global brightness.
 * @param eyes  Eye segment levels 0..100 (module scale).
 * @param quad_light  Last colour-sensor light mode written, 255 = none yet.
 * @param brightness  LED global brightness 0..100.
 * @param sound_kind  0 none, 1 tone, 2 PCM play, 3 speech stream.
 * @param flags  bit0 LED frame known, bit1 eyes known.
 */
#ifdef MAVLINK_USE_CONVENIENCE_FUNCTIONS

static inline void mavlink_msg_openmbot_presentation_send(mavlink_channel_t chan, uint32_t time_boot_ms, uint32_t screen_counter, uint32_t sound_counter, uint16_t screen_tag, uint16_t sound_a, uint16_t sound_b, const uint8_t *led_rgb, const uint8_t *eyes, uint8_t quad_light, uint8_t brightness, uint8_t sound_kind, uint8_t flags)
{
#if MAVLINK_NEED_BYTE_SWAP || !MAVLINK_ALIGNED_FIELDS
    char buf[MAVLINK_MSG_ID_OPENMBOT_PRESENTATION_LEN];
    _mav_put_uint32_t(buf, 0, time_boot_ms);
    _mav_put_uint32_t(buf, 4, screen_counter);
    _mav_put_uint32_t(buf, 8, sound_counter);
    _mav_put_uint16_t(buf, 12, screen_tag);
    _mav_put_uint16_t(buf, 14, sound_a);
    _mav_put_uint16_t(buf, 16, sound_b);
    _mav_put_uint8_t(buf, 41, quad_light);
    _mav_put_uint8_t(buf, 42, brightness);
    _mav_put_uint8_t(buf, 43, sound_kind);
    _mav_put_uint8_t(buf, 44, flags);
    _mav_put_uint8_t_array(buf, 18, led_rgb, 15);
    _mav_put_uint8_t_array(buf, 33, eyes, 8);
    _mav_finalize_message_chan_send(chan, MAVLINK_MSG_ID_OPENMBOT_PRESENTATION, buf, MAVLINK_MSG_ID_OPENMBOT_PRESENTATION_MIN_LEN, MAVLINK_MSG_ID_OPENMBOT_PRESENTATION_LEN, MAVLINK_MSG_ID_OPENMBOT_PRESENTATION_CRC);
#else
    mavlink_openmbot_presentation_t packet;
    packet.time_boot_ms = time_boot_ms;
    packet.screen_counter = screen_counter;
    packet.sound_counter = sound_counter;
    packet.screen_tag = screen_tag;
    packet.sound_a = sound_a;
    packet.sound_b = sound_b;
    packet.quad_light = quad_light;
    packet.brightness = brightness;
    packet.sound_kind = sound_kind;
    packet.flags = flags;
    mav_array_memcpy(packet.led_rgb, led_rgb, sizeof(uint8_t)*15);
    mav_array_memcpy(packet.eyes, eyes, sizeof(uint8_t)*8);
    _mav_finalize_message_chan_send(chan, MAVLINK_MSG_ID_OPENMBOT_PRESENTATION, (const char *)&packet, MAVLINK_MSG_ID_OPENMBOT_PRESENTATION_MIN_LEN, MAVLINK_MSG_ID_OPENMBOT_PRESENTATION_LEN, MAVLINK_MSG_ID_OPENMBOT_PRESENTATION_CRC);
#endif
}

/**
 * @brief Send a openmbot_presentation message
 * @param chan MAVLink channel to send the message
 * @param struct The MAVLink struct to serialize
 */
static inline void mavlink_msg_openmbot_presentation_send_struct(mavlink_channel_t chan, const mavlink_openmbot_presentation_t* openmbot_presentation)
{
#if MAVLINK_NEED_BYTE_SWAP || !MAVLINK_ALIGNED_FIELDS
    mavlink_msg_openmbot_presentation_send(chan, openmbot_presentation->time_boot_ms, openmbot_presentation->screen_counter, openmbot_presentation->sound_counter, openmbot_presentation->screen_tag, openmbot_presentation->sound_a, openmbot_presentation->sound_b, openmbot_presentation->led_rgb, openmbot_presentation->eyes, openmbot_presentation->quad_light, openmbot_presentation->brightness, openmbot_presentation->sound_kind, openmbot_presentation->flags);
#else
    _mav_finalize_message_chan_send(chan, MAVLINK_MSG_ID_OPENMBOT_PRESENTATION, (const char *)openmbot_presentation, MAVLINK_MSG_ID_OPENMBOT_PRESENTATION_MIN_LEN, MAVLINK_MSG_ID_OPENMBOT_PRESENTATION_LEN, MAVLINK_MSG_ID_OPENMBOT_PRESENTATION_CRC);
#endif
}

#if MAVLINK_MSG_ID_OPENMBOT_PRESENTATION_LEN <= MAVLINK_MAX_PAYLOAD_LEN
/*
  This variant of _send() can be used to save stack space by reusing
  memory from the receive buffer.  The caller provides a
  mavlink_message_t which is the size of a full mavlink message. This
  is usually the receive buffer for the channel, and allows a reply to an
  incoming message with minimum stack space usage.
 */
static inline void mavlink_msg_openmbot_presentation_send_buf(mavlink_message_t *msgbuf, mavlink_channel_t chan,  uint32_t time_boot_ms, uint32_t screen_counter, uint32_t sound_counter, uint16_t screen_tag, uint16_t sound_a, uint16_t sound_b, const uint8_t *led_rgb, const uint8_t *eyes, uint8_t quad_light, uint8_t brightness, uint8_t sound_kind, uint8_t flags)
{
#if MAVLINK_NEED_BYTE_SWAP || !MAVLINK_ALIGNED_FIELDS
    char *buf = (char *)msgbuf;
    _mav_put_uint32_t(buf, 0, time_boot_ms);
    _mav_put_uint32_t(buf, 4, screen_counter);
    _mav_put_uint32_t(buf, 8, sound_counter);
    _mav_put_uint16_t(buf, 12, screen_tag);
    _mav_put_uint16_t(buf, 14, sound_a);
    _mav_put_uint16_t(buf, 16, sound_b);
    _mav_put_uint8_t(buf, 41, quad_light);
    _mav_put_uint8_t(buf, 42, brightness);
    _mav_put_uint8_t(buf, 43, sound_kind);
    _mav_put_uint8_t(buf, 44, flags);
    _mav_put_uint8_t_array(buf, 18, led_rgb, 15);
    _mav_put_uint8_t_array(buf, 33, eyes, 8);
    _mav_finalize_message_chan_send(chan, MAVLINK_MSG_ID_OPENMBOT_PRESENTATION, buf, MAVLINK_MSG_ID_OPENMBOT_PRESENTATION_MIN_LEN, MAVLINK_MSG_ID_OPENMBOT_PRESENTATION_LEN, MAVLINK_MSG_ID_OPENMBOT_PRESENTATION_CRC);
#else
    mavlink_openmbot_presentation_t *packet = (mavlink_openmbot_presentation_t *)msgbuf;
    packet->time_boot_ms = time_boot_ms;
    packet->screen_counter = screen_counter;
    packet->sound_counter = sound_counter;
    packet->screen_tag = screen_tag;
    packet->sound_a = sound_a;
    packet->sound_b = sound_b;
    packet->quad_light = quad_light;
    packet->brightness = brightness;
    packet->sound_kind = sound_kind;
    packet->flags = flags;
    mav_array_memcpy(packet->led_rgb, led_rgb, sizeof(uint8_t)*15);
    mav_array_memcpy(packet->eyes, eyes, sizeof(uint8_t)*8);
    _mav_finalize_message_chan_send(chan, MAVLINK_MSG_ID_OPENMBOT_PRESENTATION, (const char *)packet, MAVLINK_MSG_ID_OPENMBOT_PRESENTATION_MIN_LEN, MAVLINK_MSG_ID_OPENMBOT_PRESENTATION_LEN, MAVLINK_MSG_ID_OPENMBOT_PRESENTATION_CRC);
#endif
}
#endif

#endif

// MESSAGE OPENMBOT_PRESENTATION UNPACKING


/**
 * @brief Get field time_boot_ms from openmbot_presentation message
 *
 * @return [ms] Robot clock (esp_timer) of the newest change.
 */
static inline uint32_t mavlink_msg_openmbot_presentation_get_time_boot_ms(const mavlink_message_t* msg)
{
    return _MAV_RETURN_uint32_t(msg,  0);
}

/**
 * @brief Get field screen_counter from openmbot_presentation message
 *
 * @return  Screen redraws since boot.
 */
static inline uint32_t mavlink_msg_openmbot_presentation_get_screen_counter(const mavlink_message_t* msg)
{
    return _MAV_RETURN_uint32_t(msg,  4);
}

/**
 * @brief Get field sound_counter from openmbot_presentation message
 *
 * @return  Sounds started since boot (tone, PCM play, speech stream).
 */
static inline uint32_t mavlink_msg_openmbot_presentation_get_sound_counter(const mavlink_message_t* msg)
{
    return _MAV_RETURN_uint32_t(msg,  8);
}

/**
 * @brief Get field screen_tag from openmbot_presentation message
 *
 * @return  16-bit content tag of the last redraw (hash of the mode word).
 */
static inline uint16_t mavlink_msg_openmbot_presentation_get_screen_tag(const mavlink_message_t* msg)
{
    return _MAV_RETURN_uint16_t(msg,  12);
}

/**
 * @brief Get field sound_a from openmbot_presentation message
 *
 * @return  Last tone: Hz; 0 for PCM and streams.
 */
static inline uint16_t mavlink_msg_openmbot_presentation_get_sound_a(const mavlink_message_t* msg)
{
    return _MAV_RETURN_uint16_t(msg,  14);
}

/**
 * @brief Get field sound_b from openmbot_presentation message
 *
 * @return [ms] Last tone: duration; 0 for PCM and streams.
 */
static inline uint16_t mavlink_msg_openmbot_presentation_get_sound_b(const mavlink_message_t* msg)
{
    return _MAV_RETURN_uint16_t(msg,  16);
}

/**
 * @brief Get field led_rgb from openmbot_presentation message
 *
 * @return  LED 1..5 R,G,B of the last accepted frame, before the global brightness.
 */
static inline uint16_t mavlink_msg_openmbot_presentation_get_led_rgb(const mavlink_message_t* msg, uint8_t *led_rgb)
{
    return _MAV_RETURN_uint8_t_array(msg, led_rgb, 15,  18);
}

/**
 * @brief Get field eyes from openmbot_presentation message
 *
 * @return  Eye segment levels 0..100 (module scale).
 */
static inline uint16_t mavlink_msg_openmbot_presentation_get_eyes(const mavlink_message_t* msg, uint8_t *eyes)
{
    return _MAV_RETURN_uint8_t_array(msg, eyes, 8,  33);
}

/**
 * @brief Get field quad_light from openmbot_presentation message
 *
 * @return  Last colour-sensor light mode written, 255 = none yet.
 */
static inline uint8_t mavlink_msg_openmbot_presentation_get_quad_light(const mavlink_message_t* msg)
{
    return _MAV_RETURN_uint8_t(msg,  41);
}

/**
 * @brief Get field brightness from openmbot_presentation message
 *
 * @return  LED global brightness 0..100.
 */
static inline uint8_t mavlink_msg_openmbot_presentation_get_brightness(const mavlink_message_t* msg)
{
    return _MAV_RETURN_uint8_t(msg,  42);
}

/**
 * @brief Get field sound_kind from openmbot_presentation message
 *
 * @return  0 none, 1 tone, 2 PCM play, 3 speech stream.
 */
static inline uint8_t mavlink_msg_openmbot_presentation_get_sound_kind(const mavlink_message_t* msg)
{
    return _MAV_RETURN_uint8_t(msg,  43);
}

/**
 * @brief Get field flags from openmbot_presentation message
 *
 * @return  bit0 LED frame known, bit1 eyes known.
 */
static inline uint8_t mavlink_msg_openmbot_presentation_get_flags(const mavlink_message_t* msg)
{
    return _MAV_RETURN_uint8_t(msg,  44);
}

/**
 * @brief Decode a openmbot_presentation message into a struct
 *
 * @param msg The message to decode
 * @param openmbot_presentation C-struct to decode the message contents into
 */
static inline void mavlink_msg_openmbot_presentation_decode(const mavlink_message_t* msg, mavlink_openmbot_presentation_t* openmbot_presentation)
{
#if MAVLINK_NEED_BYTE_SWAP || !MAVLINK_ALIGNED_FIELDS
    openmbot_presentation->time_boot_ms = mavlink_msg_openmbot_presentation_get_time_boot_ms(msg);
    openmbot_presentation->screen_counter = mavlink_msg_openmbot_presentation_get_screen_counter(msg);
    openmbot_presentation->sound_counter = mavlink_msg_openmbot_presentation_get_sound_counter(msg);
    openmbot_presentation->screen_tag = mavlink_msg_openmbot_presentation_get_screen_tag(msg);
    openmbot_presentation->sound_a = mavlink_msg_openmbot_presentation_get_sound_a(msg);
    openmbot_presentation->sound_b = mavlink_msg_openmbot_presentation_get_sound_b(msg);
    mavlink_msg_openmbot_presentation_get_led_rgb(msg, openmbot_presentation->led_rgb);
    mavlink_msg_openmbot_presentation_get_eyes(msg, openmbot_presentation->eyes);
    openmbot_presentation->quad_light = mavlink_msg_openmbot_presentation_get_quad_light(msg);
    openmbot_presentation->brightness = mavlink_msg_openmbot_presentation_get_brightness(msg);
    openmbot_presentation->sound_kind = mavlink_msg_openmbot_presentation_get_sound_kind(msg);
    openmbot_presentation->flags = mavlink_msg_openmbot_presentation_get_flags(msg);
#else
        uint8_t len = msg->len < MAVLINK_MSG_ID_OPENMBOT_PRESENTATION_LEN? msg->len : MAVLINK_MSG_ID_OPENMBOT_PRESENTATION_LEN;
        memset(openmbot_presentation, 0, MAVLINK_MSG_ID_OPENMBOT_PRESENTATION_LEN);
    memcpy(openmbot_presentation, _MAV_PAYLOAD(msg), len);
#endif
}
