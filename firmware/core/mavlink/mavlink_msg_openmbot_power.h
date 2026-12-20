#pragma once
// MESSAGE OPENMBOT_POWER PACKING

#include <stdint.h>

#define MAVLINK_MSG_ID_OPENMBOT_POWER 42220


typedef struct __mavlink_openmbot_power_t {
 uint32_t time_boot_ms; /*< [ms] Robot clock (esp_timer).*/
 uint32_t evidence; /*<  Signals supporting the state: bit0 GPIO33 chassis sense, 1 getter 117, 2 getter 118, 3 mBuild modules, 4 getter 119, 5 getter 120, 6 battery fresh, 7 voltage rising, 8 voltage falling, 9 voltage above 4.2 V, 10 running with chassis off (USB must supply), 11 USB Link traffic, 12 shield fault.*/
 uint32_t conflicts; /*<  Signals that disagree with the verdict (same bits as evidence); bit16 charge getters disagree with each other or with the voltage trend.*/
 uint32_t since_ms; /*< [ms] Robot clock at which operating_state last changed.*/
 uint16_t battery_mv; /*< [mV] Battery voltage (fresh and plausible only), 65535 = unknown.*/
 int16_t trend_mv_min; /*< [mV] Battery voltage trend per minute over the window; 32767 = not yet known.*/
 int16_t chassis_mv; /*< [mV] Chassis-rail sense (GPIO33), -1 = unknown.*/
 uint16_t usb_link_age_s; /*< [s] Seconds since the last Link frame on UART0, 65535 = never.*/
 uint8_t operating_state; /*<  0 unknown, 1 usb_only_chassis_off, 2 on_battery, 3 on_usb_charging, 4 on_usb_full, 5 battery_low, 6 battery_critical, 7 shield_fault.*/
 uint8_t supply; /*<  0 unknown, 1 battery, 2 usb_charging, 3 usb_full.*/
 uint8_t chassis; /*<  0 unknown, 1 on, 2 off.*/
 uint8_t usb; /*<  0 none, 1 power_only (a charger or an idle computer), 2 host_active (Link traffic on UART0), 3 unknown.*/
 uint8_t battery_level; /*<  0 unknown, 1 full, 2 ok, 3 low (below 3.6 V), 4 critical (below 3.4 V).*/
 uint8_t battery_percent; /*< [%] 0..100 over 3.3..4.2 V, 255 = unknown.*/
 uint8_t confidence; /*< [%] How well the evidence supports the verdict, 0..100.*/
 uint8_t flags; /*<  bit0 chassis signals disagree, bit1 trend valid, bit2 motion refused: chassis off, bit3 motion refused: battery critical.*/
 uint8_t getter_mask; /*<  Bit n set when getter_raw[n] holds a reply received within the last 5 s.*/
 uint8_t getter_raw[8]; /*<  Raw shield (block 1, 0x6707) getter payload bytes: 117, 118, 119, 120, 121, then the three bytes of 123.*/
} mavlink_openmbot_power_t;

#define MAVLINK_MSG_ID_OPENMBOT_POWER_LEN 41
#define MAVLINK_MSG_ID_OPENMBOT_POWER_MIN_LEN 41
#define MAVLINK_MSG_ID_42220_LEN 41
#define MAVLINK_MSG_ID_42220_MIN_LEN 41

#define MAVLINK_MSG_ID_OPENMBOT_POWER_CRC 144
#define MAVLINK_MSG_ID_42220_CRC 144

#define MAVLINK_MSG_OPENMBOT_POWER_FIELD_GETTER_RAW_LEN 8

#if MAVLINK_COMMAND_24BIT
#define MAVLINK_MESSAGE_INFO_OPENMBOT_POWER { \
    42220, \
    "OPENMBOT_POWER", \
    18, \
    {  { "time_boot_ms", NULL, MAVLINK_TYPE_UINT32_T, 0, 0, offsetof(mavlink_openmbot_power_t, time_boot_ms) }, \
         { "evidence", NULL, MAVLINK_TYPE_UINT32_T, 0, 4, offsetof(mavlink_openmbot_power_t, evidence) }, \
         { "conflicts", NULL, MAVLINK_TYPE_UINT32_T, 0, 8, offsetof(mavlink_openmbot_power_t, conflicts) }, \
         { "since_ms", NULL, MAVLINK_TYPE_UINT32_T, 0, 12, offsetof(mavlink_openmbot_power_t, since_ms) }, \
         { "battery_mv", NULL, MAVLINK_TYPE_UINT16_T, 0, 16, offsetof(mavlink_openmbot_power_t, battery_mv) }, \
         { "trend_mv_min", NULL, MAVLINK_TYPE_INT16_T, 0, 18, offsetof(mavlink_openmbot_power_t, trend_mv_min) }, \
         { "chassis_mv", NULL, MAVLINK_TYPE_INT16_T, 0, 20, offsetof(mavlink_openmbot_power_t, chassis_mv) }, \
         { "usb_link_age_s", NULL, MAVLINK_TYPE_UINT16_T, 0, 22, offsetof(mavlink_openmbot_power_t, usb_link_age_s) }, \
         { "operating_state", NULL, MAVLINK_TYPE_UINT8_T, 0, 24, offsetof(mavlink_openmbot_power_t, operating_state) }, \
         { "supply", NULL, MAVLINK_TYPE_UINT8_T, 0, 25, offsetof(mavlink_openmbot_power_t, supply) }, \
         { "chassis", NULL, MAVLINK_TYPE_UINT8_T, 0, 26, offsetof(mavlink_openmbot_power_t, chassis) }, \
         { "usb", NULL, MAVLINK_TYPE_UINT8_T, 0, 27, offsetof(mavlink_openmbot_power_t, usb) }, \
         { "battery_level", NULL, MAVLINK_TYPE_UINT8_T, 0, 28, offsetof(mavlink_openmbot_power_t, battery_level) }, \
         { "battery_percent", NULL, MAVLINK_TYPE_UINT8_T, 0, 29, offsetof(mavlink_openmbot_power_t, battery_percent) }, \
         { "confidence", NULL, MAVLINK_TYPE_UINT8_T, 0, 30, offsetof(mavlink_openmbot_power_t, confidence) }, \
         { "flags", NULL, MAVLINK_TYPE_UINT8_T, 0, 31, offsetof(mavlink_openmbot_power_t, flags) }, \
         { "getter_mask", NULL, MAVLINK_TYPE_UINT8_T, 0, 32, offsetof(mavlink_openmbot_power_t, getter_mask) }, \
         { "getter_raw", NULL, MAVLINK_TYPE_UINT8_T, 8, 33, offsetof(mavlink_openmbot_power_t, getter_raw) }, \
         } \
}
#else
#define MAVLINK_MESSAGE_INFO_OPENMBOT_POWER { \
    "OPENMBOT_POWER", \
    18, \
    {  { "time_boot_ms", NULL, MAVLINK_TYPE_UINT32_T, 0, 0, offsetof(mavlink_openmbot_power_t, time_boot_ms) }, \
         { "evidence", NULL, MAVLINK_TYPE_UINT32_T, 0, 4, offsetof(mavlink_openmbot_power_t, evidence) }, \
         { "conflicts", NULL, MAVLINK_TYPE_UINT32_T, 0, 8, offsetof(mavlink_openmbot_power_t, conflicts) }, \
         { "since_ms", NULL, MAVLINK_TYPE_UINT32_T, 0, 12, offsetof(mavlink_openmbot_power_t, since_ms) }, \
         { "battery_mv", NULL, MAVLINK_TYPE_UINT16_T, 0, 16, offsetof(mavlink_openmbot_power_t, battery_mv) }, \
         { "trend_mv_min", NULL, MAVLINK_TYPE_INT16_T, 0, 18, offsetof(mavlink_openmbot_power_t, trend_mv_min) }, \
         { "chassis_mv", NULL, MAVLINK_TYPE_INT16_T, 0, 20, offsetof(mavlink_openmbot_power_t, chassis_mv) }, \
         { "usb_link_age_s", NULL, MAVLINK_TYPE_UINT16_T, 0, 22, offsetof(mavlink_openmbot_power_t, usb_link_age_s) }, \
         { "operating_state", NULL, MAVLINK_TYPE_UINT8_T, 0, 24, offsetof(mavlink_openmbot_power_t, operating_state) }, \
         { "supply", NULL, MAVLINK_TYPE_UINT8_T, 0, 25, offsetof(mavlink_openmbot_power_t, supply) }, \
         { "chassis", NULL, MAVLINK_TYPE_UINT8_T, 0, 26, offsetof(mavlink_openmbot_power_t, chassis) }, \
         { "usb", NULL, MAVLINK_TYPE_UINT8_T, 0, 27, offsetof(mavlink_openmbot_power_t, usb) }, \
         { "battery_level", NULL, MAVLINK_TYPE_UINT8_T, 0, 28, offsetof(mavlink_openmbot_power_t, battery_level) }, \
         { "battery_percent", NULL, MAVLINK_TYPE_UINT8_T, 0, 29, offsetof(mavlink_openmbot_power_t, battery_percent) }, \
         { "confidence", NULL, MAVLINK_TYPE_UINT8_T, 0, 30, offsetof(mavlink_openmbot_power_t, confidence) }, \
         { "flags", NULL, MAVLINK_TYPE_UINT8_T, 0, 31, offsetof(mavlink_openmbot_power_t, flags) }, \
         { "getter_mask", NULL, MAVLINK_TYPE_UINT8_T, 0, 32, offsetof(mavlink_openmbot_power_t, getter_mask) }, \
         { "getter_raw", NULL, MAVLINK_TYPE_UINT8_T, 8, 33, offsetof(mavlink_openmbot_power_t, getter_raw) }, \
         } \
}
#endif

/**
 * @brief Pack a openmbot_power message
 * @param system_id ID of this system
 * @param component_id ID of this component (e.g. 200 for IMU)
 * @param msg The MAVLink message to compress the data into
 *
 * @param time_boot_ms [ms] Robot clock (esp_timer).
 * @param evidence  Signals supporting the state: bit0 GPIO33 chassis sense, 1 getter 117, 2 getter 118, 3 mBuild modules, 4 getter 119, 5 getter 120, 6 battery fresh, 7 voltage rising, 8 voltage falling, 9 voltage above 4.2 V, 10 running with chassis off (USB must supply), 11 USB Link traffic, 12 shield fault.
 * @param conflicts  Signals that disagree with the verdict (same bits as evidence); bit16 charge getters disagree with each other or with the voltage trend.
 * @param since_ms [ms] Robot clock at which operating_state last changed.
 * @param battery_mv [mV] Battery voltage (fresh and plausible only), 65535 = unknown.
 * @param trend_mv_min [mV] Battery voltage trend per minute over the window; 32767 = not yet known.
 * @param chassis_mv [mV] Chassis-rail sense (GPIO33), -1 = unknown.
 * @param usb_link_age_s [s] Seconds since the last Link frame on UART0, 65535 = never.
 * @param operating_state  0 unknown, 1 usb_only_chassis_off, 2 on_battery, 3 on_usb_charging, 4 on_usb_full, 5 battery_low, 6 battery_critical, 7 shield_fault.
 * @param supply  0 unknown, 1 battery, 2 usb_charging, 3 usb_full.
 * @param chassis  0 unknown, 1 on, 2 off.
 * @param usb  0 none, 1 power_only (a charger or an idle computer), 2 host_active (Link traffic on UART0), 3 unknown.
 * @param battery_level  0 unknown, 1 full, 2 ok, 3 low (below 3.6 V), 4 critical (below 3.4 V).
 * @param battery_percent [%] 0..100 over 3.3..4.2 V, 255 = unknown.
 * @param confidence [%] How well the evidence supports the verdict, 0..100.
 * @param flags  bit0 chassis signals disagree, bit1 trend valid, bit2 motion refused: chassis off, bit3 motion refused: battery critical.
 * @param getter_mask  Bit n set when getter_raw[n] holds a reply received within the last 5 s.
 * @param getter_raw  Raw shield (block 1, 0x6707) getter payload bytes: 117, 118, 119, 120, 121, then the three bytes of 123.
 * @return length of the message in bytes (excluding serial stream start sign)
 */
static inline uint16_t mavlink_msg_openmbot_power_pack(uint8_t system_id, uint8_t component_id, mavlink_message_t* msg,
                               uint32_t time_boot_ms, uint32_t evidence, uint32_t conflicts, uint32_t since_ms, uint16_t battery_mv, int16_t trend_mv_min, int16_t chassis_mv, uint16_t usb_link_age_s, uint8_t operating_state, uint8_t supply, uint8_t chassis, uint8_t usb, uint8_t battery_level, uint8_t battery_percent, uint8_t confidence, uint8_t flags, uint8_t getter_mask, const uint8_t *getter_raw)
{
#if MAVLINK_NEED_BYTE_SWAP || !MAVLINK_ALIGNED_FIELDS
    char buf[MAVLINK_MSG_ID_OPENMBOT_POWER_LEN];
    _mav_put_uint32_t(buf, 0, time_boot_ms);
    _mav_put_uint32_t(buf, 4, evidence);
    _mav_put_uint32_t(buf, 8, conflicts);
    _mav_put_uint32_t(buf, 12, since_ms);
    _mav_put_uint16_t(buf, 16, battery_mv);
    _mav_put_int16_t(buf, 18, trend_mv_min);
    _mav_put_int16_t(buf, 20, chassis_mv);
    _mav_put_uint16_t(buf, 22, usb_link_age_s);
    _mav_put_uint8_t(buf, 24, operating_state);
    _mav_put_uint8_t(buf, 25, supply);
    _mav_put_uint8_t(buf, 26, chassis);
    _mav_put_uint8_t(buf, 27, usb);
    _mav_put_uint8_t(buf, 28, battery_level);
    _mav_put_uint8_t(buf, 29, battery_percent);
    _mav_put_uint8_t(buf, 30, confidence);
    _mav_put_uint8_t(buf, 31, flags);
    _mav_put_uint8_t(buf, 32, getter_mask);
    _mav_put_uint8_t_array(buf, 33, getter_raw, 8);
        memcpy(_MAV_PAYLOAD_NON_CONST(msg), buf, MAVLINK_MSG_ID_OPENMBOT_POWER_LEN);
#else
    mavlink_openmbot_power_t packet;
    packet.time_boot_ms = time_boot_ms;
    packet.evidence = evidence;
    packet.conflicts = conflicts;
    packet.since_ms = since_ms;
    packet.battery_mv = battery_mv;
    packet.trend_mv_min = trend_mv_min;
    packet.chassis_mv = chassis_mv;
    packet.usb_link_age_s = usb_link_age_s;
    packet.operating_state = operating_state;
    packet.supply = supply;
    packet.chassis = chassis;
    packet.usb = usb;
    packet.battery_level = battery_level;
    packet.battery_percent = battery_percent;
    packet.confidence = confidence;
    packet.flags = flags;
    packet.getter_mask = getter_mask;
    mav_array_memcpy(packet.getter_raw, getter_raw, sizeof(uint8_t)*8);
        memcpy(_MAV_PAYLOAD_NON_CONST(msg), &packet, MAVLINK_MSG_ID_OPENMBOT_POWER_LEN);
#endif

    msg->msgid = MAVLINK_MSG_ID_OPENMBOT_POWER;
    return mavlink_finalize_message(msg, system_id, component_id, MAVLINK_MSG_ID_OPENMBOT_POWER_MIN_LEN, MAVLINK_MSG_ID_OPENMBOT_POWER_LEN, MAVLINK_MSG_ID_OPENMBOT_POWER_CRC);
}

/**
 * @brief Pack a openmbot_power message
 * @param system_id ID of this system
 * @param component_id ID of this component (e.g. 200 for IMU)
 * @param status MAVLink status structure
 * @param msg The MAVLink message to compress the data into
 *
 * @param time_boot_ms [ms] Robot clock (esp_timer).
 * @param evidence  Signals supporting the state: bit0 GPIO33 chassis sense, 1 getter 117, 2 getter 118, 3 mBuild modules, 4 getter 119, 5 getter 120, 6 battery fresh, 7 voltage rising, 8 voltage falling, 9 voltage above 4.2 V, 10 running with chassis off (USB must supply), 11 USB Link traffic, 12 shield fault.
 * @param conflicts  Signals that disagree with the verdict (same bits as evidence); bit16 charge getters disagree with each other or with the voltage trend.
 * @param since_ms [ms] Robot clock at which operating_state last changed.
 * @param battery_mv [mV] Battery voltage (fresh and plausible only), 65535 = unknown.
 * @param trend_mv_min [mV] Battery voltage trend per minute over the window; 32767 = not yet known.
 * @param chassis_mv [mV] Chassis-rail sense (GPIO33), -1 = unknown.
 * @param usb_link_age_s [s] Seconds since the last Link frame on UART0, 65535 = never.
 * @param operating_state  0 unknown, 1 usb_only_chassis_off, 2 on_battery, 3 on_usb_charging, 4 on_usb_full, 5 battery_low, 6 battery_critical, 7 shield_fault.
 * @param supply  0 unknown, 1 battery, 2 usb_charging, 3 usb_full.
 * @param chassis  0 unknown, 1 on, 2 off.
 * @param usb  0 none, 1 power_only (a charger or an idle computer), 2 host_active (Link traffic on UART0), 3 unknown.
 * @param battery_level  0 unknown, 1 full, 2 ok, 3 low (below 3.6 V), 4 critical (below 3.4 V).
 * @param battery_percent [%] 0..100 over 3.3..4.2 V, 255 = unknown.
 * @param confidence [%] How well the evidence supports the verdict, 0..100.
 * @param flags  bit0 chassis signals disagree, bit1 trend valid, bit2 motion refused: chassis off, bit3 motion refused: battery critical.
 * @param getter_mask  Bit n set when getter_raw[n] holds a reply received within the last 5 s.
 * @param getter_raw  Raw shield (block 1, 0x6707) getter payload bytes: 117, 118, 119, 120, 121, then the three bytes of 123.
 * @return length of the message in bytes (excluding serial stream start sign)
 */
static inline uint16_t mavlink_msg_openmbot_power_pack_status(uint8_t system_id, uint8_t component_id, mavlink_status_t *_status, mavlink_message_t* msg,
                               uint32_t time_boot_ms, uint32_t evidence, uint32_t conflicts, uint32_t since_ms, uint16_t battery_mv, int16_t trend_mv_min, int16_t chassis_mv, uint16_t usb_link_age_s, uint8_t operating_state, uint8_t supply, uint8_t chassis, uint8_t usb, uint8_t battery_level, uint8_t battery_percent, uint8_t confidence, uint8_t flags, uint8_t getter_mask, const uint8_t *getter_raw)
{
#if MAVLINK_NEED_BYTE_SWAP || !MAVLINK_ALIGNED_FIELDS
    char buf[MAVLINK_MSG_ID_OPENMBOT_POWER_LEN];
    _mav_put_uint32_t(buf, 0, time_boot_ms);
    _mav_put_uint32_t(buf, 4, evidence);
    _mav_put_uint32_t(buf, 8, conflicts);
    _mav_put_uint32_t(buf, 12, since_ms);
    _mav_put_uint16_t(buf, 16, battery_mv);
    _mav_put_int16_t(buf, 18, trend_mv_min);
    _mav_put_int16_t(buf, 20, chassis_mv);
    _mav_put_uint16_t(buf, 22, usb_link_age_s);
    _mav_put_uint8_t(buf, 24, operating_state);
    _mav_put_uint8_t(buf, 25, supply);
    _mav_put_uint8_t(buf, 26, chassis);
    _mav_put_uint8_t(buf, 27, usb);
    _mav_put_uint8_t(buf, 28, battery_level);
    _mav_put_uint8_t(buf, 29, battery_percent);
    _mav_put_uint8_t(buf, 30, confidence);
    _mav_put_uint8_t(buf, 31, flags);
    _mav_put_uint8_t(buf, 32, getter_mask);
    _mav_put_uint8_t_array(buf, 33, getter_raw, 8);
        memcpy(_MAV_PAYLOAD_NON_CONST(msg), buf, MAVLINK_MSG_ID_OPENMBOT_POWER_LEN);
#else
    mavlink_openmbot_power_t packet;
    packet.time_boot_ms = time_boot_ms;
    packet.evidence = evidence;
    packet.conflicts = conflicts;
    packet.since_ms = since_ms;
    packet.battery_mv = battery_mv;
    packet.trend_mv_min = trend_mv_min;
    packet.chassis_mv = chassis_mv;
    packet.usb_link_age_s = usb_link_age_s;
    packet.operating_state = operating_state;
    packet.supply = supply;
    packet.chassis = chassis;
    packet.usb = usb;
    packet.battery_level = battery_level;
    packet.battery_percent = battery_percent;
    packet.confidence = confidence;
    packet.flags = flags;
    packet.getter_mask = getter_mask;
    mav_array_memcpy(packet.getter_raw, getter_raw, sizeof(uint8_t)*8);
        memcpy(_MAV_PAYLOAD_NON_CONST(msg), &packet, MAVLINK_MSG_ID_OPENMBOT_POWER_LEN);
#endif

    msg->msgid = MAVLINK_MSG_ID_OPENMBOT_POWER;
#if MAVLINK_CRC_EXTRA
    return mavlink_finalize_message_buffer(msg, system_id, component_id, _status, MAVLINK_MSG_ID_OPENMBOT_POWER_MIN_LEN, MAVLINK_MSG_ID_OPENMBOT_POWER_LEN, MAVLINK_MSG_ID_OPENMBOT_POWER_CRC);
#else
    return mavlink_finalize_message_buffer(msg, system_id, component_id, _status, MAVLINK_MSG_ID_OPENMBOT_POWER_MIN_LEN, MAVLINK_MSG_ID_OPENMBOT_POWER_LEN);
#endif
}

/**
 * @brief Pack a openmbot_power message on a channel
 * @param system_id ID of this system
 * @param component_id ID of this component (e.g. 200 for IMU)
 * @param chan The MAVLink channel this message will be sent over
 * @param msg The MAVLink message to compress the data into
 * @param time_boot_ms [ms] Robot clock (esp_timer).
 * @param evidence  Signals supporting the state: bit0 GPIO33 chassis sense, 1 getter 117, 2 getter 118, 3 mBuild modules, 4 getter 119, 5 getter 120, 6 battery fresh, 7 voltage rising, 8 voltage falling, 9 voltage above 4.2 V, 10 running with chassis off (USB must supply), 11 USB Link traffic, 12 shield fault.
 * @param conflicts  Signals that disagree with the verdict (same bits as evidence); bit16 charge getters disagree with each other or with the voltage trend.
 * @param since_ms [ms] Robot clock at which operating_state last changed.
 * @param battery_mv [mV] Battery voltage (fresh and plausible only), 65535 = unknown.
 * @param trend_mv_min [mV] Battery voltage trend per minute over the window; 32767 = not yet known.
 * @param chassis_mv [mV] Chassis-rail sense (GPIO33), -1 = unknown.
 * @param usb_link_age_s [s] Seconds since the last Link frame on UART0, 65535 = never.
 * @param operating_state  0 unknown, 1 usb_only_chassis_off, 2 on_battery, 3 on_usb_charging, 4 on_usb_full, 5 battery_low, 6 battery_critical, 7 shield_fault.
 * @param supply  0 unknown, 1 battery, 2 usb_charging, 3 usb_full.
 * @param chassis  0 unknown, 1 on, 2 off.
 * @param usb  0 none, 1 power_only (a charger or an idle computer), 2 host_active (Link traffic on UART0), 3 unknown.
 * @param battery_level  0 unknown, 1 full, 2 ok, 3 low (below 3.6 V), 4 critical (below 3.4 V).
 * @param battery_percent [%] 0..100 over 3.3..4.2 V, 255 = unknown.
 * @param confidence [%] How well the evidence supports the verdict, 0..100.
 * @param flags  bit0 chassis signals disagree, bit1 trend valid, bit2 motion refused: chassis off, bit3 motion refused: battery critical.
 * @param getter_mask  Bit n set when getter_raw[n] holds a reply received within the last 5 s.
 * @param getter_raw  Raw shield (block 1, 0x6707) getter payload bytes: 117, 118, 119, 120, 121, then the three bytes of 123.
 * @return length of the message in bytes (excluding serial stream start sign)
 */
static inline uint16_t mavlink_msg_openmbot_power_pack_chan(uint8_t system_id, uint8_t component_id, uint8_t chan,
                               mavlink_message_t* msg,
                                   uint32_t time_boot_ms,uint32_t evidence,uint32_t conflicts,uint32_t since_ms,uint16_t battery_mv,int16_t trend_mv_min,int16_t chassis_mv,uint16_t usb_link_age_s,uint8_t operating_state,uint8_t supply,uint8_t chassis,uint8_t usb,uint8_t battery_level,uint8_t battery_percent,uint8_t confidence,uint8_t flags,uint8_t getter_mask,const uint8_t *getter_raw)
{
#if MAVLINK_NEED_BYTE_SWAP || !MAVLINK_ALIGNED_FIELDS
    char buf[MAVLINK_MSG_ID_OPENMBOT_POWER_LEN];
    _mav_put_uint32_t(buf, 0, time_boot_ms);
    _mav_put_uint32_t(buf, 4, evidence);
    _mav_put_uint32_t(buf, 8, conflicts);
    _mav_put_uint32_t(buf, 12, since_ms);
    _mav_put_uint16_t(buf, 16, battery_mv);
    _mav_put_int16_t(buf, 18, trend_mv_min);
    _mav_put_int16_t(buf, 20, chassis_mv);
    _mav_put_uint16_t(buf, 22, usb_link_age_s);
    _mav_put_uint8_t(buf, 24, operating_state);
    _mav_put_uint8_t(buf, 25, supply);
    _mav_put_uint8_t(buf, 26, chassis);
    _mav_put_uint8_t(buf, 27, usb);
    _mav_put_uint8_t(buf, 28, battery_level);
    _mav_put_uint8_t(buf, 29, battery_percent);
    _mav_put_uint8_t(buf, 30, confidence);
    _mav_put_uint8_t(buf, 31, flags);
    _mav_put_uint8_t(buf, 32, getter_mask);
    _mav_put_uint8_t_array(buf, 33, getter_raw, 8);
        memcpy(_MAV_PAYLOAD_NON_CONST(msg), buf, MAVLINK_MSG_ID_OPENMBOT_POWER_LEN);
#else
    mavlink_openmbot_power_t packet;
    packet.time_boot_ms = time_boot_ms;
    packet.evidence = evidence;
    packet.conflicts = conflicts;
    packet.since_ms = since_ms;
    packet.battery_mv = battery_mv;
    packet.trend_mv_min = trend_mv_min;
    packet.chassis_mv = chassis_mv;
    packet.usb_link_age_s = usb_link_age_s;
    packet.operating_state = operating_state;
    packet.supply = supply;
    packet.chassis = chassis;
    packet.usb = usb;
    packet.battery_level = battery_level;
    packet.battery_percent = battery_percent;
    packet.confidence = confidence;
    packet.flags = flags;
    packet.getter_mask = getter_mask;
    mav_array_memcpy(packet.getter_raw, getter_raw, sizeof(uint8_t)*8);
        memcpy(_MAV_PAYLOAD_NON_CONST(msg), &packet, MAVLINK_MSG_ID_OPENMBOT_POWER_LEN);
#endif

    msg->msgid = MAVLINK_MSG_ID_OPENMBOT_POWER;
    return mavlink_finalize_message_chan(msg, system_id, component_id, chan, MAVLINK_MSG_ID_OPENMBOT_POWER_MIN_LEN, MAVLINK_MSG_ID_OPENMBOT_POWER_LEN, MAVLINK_MSG_ID_OPENMBOT_POWER_CRC);
}

/**
 * @brief Encode a openmbot_power struct
 *
 * @param system_id ID of this system
 * @param component_id ID of this component (e.g. 200 for IMU)
 * @param msg The MAVLink message to compress the data into
 * @param openmbot_power C-struct to read the message contents from
 */
static inline uint16_t mavlink_msg_openmbot_power_encode(uint8_t system_id, uint8_t component_id, mavlink_message_t* msg, const mavlink_openmbot_power_t* openmbot_power)
{
    return mavlink_msg_openmbot_power_pack(system_id, component_id, msg, openmbot_power->time_boot_ms, openmbot_power->evidence, openmbot_power->conflicts, openmbot_power->since_ms, openmbot_power->battery_mv, openmbot_power->trend_mv_min, openmbot_power->chassis_mv, openmbot_power->usb_link_age_s, openmbot_power->operating_state, openmbot_power->supply, openmbot_power->chassis, openmbot_power->usb, openmbot_power->battery_level, openmbot_power->battery_percent, openmbot_power->confidence, openmbot_power->flags, openmbot_power->getter_mask, openmbot_power->getter_raw);
}

/**
 * @brief Encode a openmbot_power struct on a channel
 *
 * @param system_id ID of this system
 * @param component_id ID of this component (e.g. 200 for IMU)
 * @param chan The MAVLink channel this message will be sent over
 * @param msg The MAVLink message to compress the data into
 * @param openmbot_power C-struct to read the message contents from
 */
static inline uint16_t mavlink_msg_openmbot_power_encode_chan(uint8_t system_id, uint8_t component_id, uint8_t chan, mavlink_message_t* msg, const mavlink_openmbot_power_t* openmbot_power)
{
    return mavlink_msg_openmbot_power_pack_chan(system_id, component_id, chan, msg, openmbot_power->time_boot_ms, openmbot_power->evidence, openmbot_power->conflicts, openmbot_power->since_ms, openmbot_power->battery_mv, openmbot_power->trend_mv_min, openmbot_power->chassis_mv, openmbot_power->usb_link_age_s, openmbot_power->operating_state, openmbot_power->supply, openmbot_power->chassis, openmbot_power->usb, openmbot_power->battery_level, openmbot_power->battery_percent, openmbot_power->confidence, openmbot_power->flags, openmbot_power->getter_mask, openmbot_power->getter_raw);
}

/**
 * @brief Encode a openmbot_power struct with provided status structure
 *
 * @param system_id ID of this system
 * @param component_id ID of this component (e.g. 200 for IMU)
 * @param status MAVLink status structure
 * @param msg The MAVLink message to compress the data into
 * @param openmbot_power C-struct to read the message contents from
 */
static inline uint16_t mavlink_msg_openmbot_power_encode_status(uint8_t system_id, uint8_t component_id, mavlink_status_t* _status, mavlink_message_t* msg, const mavlink_openmbot_power_t* openmbot_power)
{
    return mavlink_msg_openmbot_power_pack_status(system_id, component_id, _status, msg,  openmbot_power->time_boot_ms, openmbot_power->evidence, openmbot_power->conflicts, openmbot_power->since_ms, openmbot_power->battery_mv, openmbot_power->trend_mv_min, openmbot_power->chassis_mv, openmbot_power->usb_link_age_s, openmbot_power->operating_state, openmbot_power->supply, openmbot_power->chassis, openmbot_power->usb, openmbot_power->battery_level, openmbot_power->battery_percent, openmbot_power->confidence, openmbot_power->flags, openmbot_power->getter_mask, openmbot_power->getter_raw);
}

/**
 * @brief Send a openmbot_power message
 * @param chan MAVLink channel to send the message
 *
 * @param time_boot_ms [ms] Robot clock (esp_timer).
 * @param evidence  Signals supporting the state: bit0 GPIO33 chassis sense, 1 getter 117, 2 getter 118, 3 mBuild modules, 4 getter 119, 5 getter 120, 6 battery fresh, 7 voltage rising, 8 voltage falling, 9 voltage above 4.2 V, 10 running with chassis off (USB must supply), 11 USB Link traffic, 12 shield fault.
 * @param conflicts  Signals that disagree with the verdict (same bits as evidence); bit16 charge getters disagree with each other or with the voltage trend.
 * @param since_ms [ms] Robot clock at which operating_state last changed.
 * @param battery_mv [mV] Battery voltage (fresh and plausible only), 65535 = unknown.
 * @param trend_mv_min [mV] Battery voltage trend per minute over the window; 32767 = not yet known.
 * @param chassis_mv [mV] Chassis-rail sense (GPIO33), -1 = unknown.
 * @param usb_link_age_s [s] Seconds since the last Link frame on UART0, 65535 = never.
 * @param operating_state  0 unknown, 1 usb_only_chassis_off, 2 on_battery, 3 on_usb_charging, 4 on_usb_full, 5 battery_low, 6 battery_critical, 7 shield_fault.
 * @param supply  0 unknown, 1 battery, 2 usb_charging, 3 usb_full.
 * @param chassis  0 unknown, 1 on, 2 off.
 * @param usb  0 none, 1 power_only (a charger or an idle computer), 2 host_active (Link traffic on UART0), 3 unknown.
 * @param battery_level  0 unknown, 1 full, 2 ok, 3 low (below 3.6 V), 4 critical (below 3.4 V).
 * @param battery_percent [%] 0..100 over 3.3..4.2 V, 255 = unknown.
 * @param confidence [%] How well the evidence supports the verdict, 0..100.
 * @param flags  bit0 chassis signals disagree, bit1 trend valid, bit2 motion refused: chassis off, bit3 motion refused: battery critical.
 * @param getter_mask  Bit n set when getter_raw[n] holds a reply received within the last 5 s.
 * @param getter_raw  Raw shield (block 1, 0x6707) getter payload bytes: 117, 118, 119, 120, 121, then the three bytes of 123.
 */
#ifdef MAVLINK_USE_CONVENIENCE_FUNCTIONS

static inline void mavlink_msg_openmbot_power_send(mavlink_channel_t chan, uint32_t time_boot_ms, uint32_t evidence, uint32_t conflicts, uint32_t since_ms, uint16_t battery_mv, int16_t trend_mv_min, int16_t chassis_mv, uint16_t usb_link_age_s, uint8_t operating_state, uint8_t supply, uint8_t chassis, uint8_t usb, uint8_t battery_level, uint8_t battery_percent, uint8_t confidence, uint8_t flags, uint8_t getter_mask, const uint8_t *getter_raw)
{
#if MAVLINK_NEED_BYTE_SWAP || !MAVLINK_ALIGNED_FIELDS
    char buf[MAVLINK_MSG_ID_OPENMBOT_POWER_LEN];
    _mav_put_uint32_t(buf, 0, time_boot_ms);
    _mav_put_uint32_t(buf, 4, evidence);
    _mav_put_uint32_t(buf, 8, conflicts);
    _mav_put_uint32_t(buf, 12, since_ms);
    _mav_put_uint16_t(buf, 16, battery_mv);
    _mav_put_int16_t(buf, 18, trend_mv_min);
    _mav_put_int16_t(buf, 20, chassis_mv);
    _mav_put_uint16_t(buf, 22, usb_link_age_s);
    _mav_put_uint8_t(buf, 24, operating_state);
    _mav_put_uint8_t(buf, 25, supply);
    _mav_put_uint8_t(buf, 26, chassis);
    _mav_put_uint8_t(buf, 27, usb);
    _mav_put_uint8_t(buf, 28, battery_level);
    _mav_put_uint8_t(buf, 29, battery_percent);
    _mav_put_uint8_t(buf, 30, confidence);
    _mav_put_uint8_t(buf, 31, flags);
    _mav_put_uint8_t(buf, 32, getter_mask);
    _mav_put_uint8_t_array(buf, 33, getter_raw, 8);
    _mav_finalize_message_chan_send(chan, MAVLINK_MSG_ID_OPENMBOT_POWER, buf, MAVLINK_MSG_ID_OPENMBOT_POWER_MIN_LEN, MAVLINK_MSG_ID_OPENMBOT_POWER_LEN, MAVLINK_MSG_ID_OPENMBOT_POWER_CRC);
#else
    mavlink_openmbot_power_t packet;
    packet.time_boot_ms = time_boot_ms;
    packet.evidence = evidence;
    packet.conflicts = conflicts;
    packet.since_ms = since_ms;
    packet.battery_mv = battery_mv;
    packet.trend_mv_min = trend_mv_min;
    packet.chassis_mv = chassis_mv;
    packet.usb_link_age_s = usb_link_age_s;
    packet.operating_state = operating_state;
    packet.supply = supply;
    packet.chassis = chassis;
    packet.usb = usb;
    packet.battery_level = battery_level;
    packet.battery_percent = battery_percent;
    packet.confidence = confidence;
    packet.flags = flags;
    packet.getter_mask = getter_mask;
    mav_array_memcpy(packet.getter_raw, getter_raw, sizeof(uint8_t)*8);
    _mav_finalize_message_chan_send(chan, MAVLINK_MSG_ID_OPENMBOT_POWER, (const char *)&packet, MAVLINK_MSG_ID_OPENMBOT_POWER_MIN_LEN, MAVLINK_MSG_ID_OPENMBOT_POWER_LEN, MAVLINK_MSG_ID_OPENMBOT_POWER_CRC);
#endif
}

/**
 * @brief Send a openmbot_power message
 * @param chan MAVLink channel to send the message
 * @param struct The MAVLink struct to serialize
 */
static inline void mavlink_msg_openmbot_power_send_struct(mavlink_channel_t chan, const mavlink_openmbot_power_t* openmbot_power)
{
#if MAVLINK_NEED_BYTE_SWAP || !MAVLINK_ALIGNED_FIELDS
    mavlink_msg_openmbot_power_send(chan, openmbot_power->time_boot_ms, openmbot_power->evidence, openmbot_power->conflicts, openmbot_power->since_ms, openmbot_power->battery_mv, openmbot_power->trend_mv_min, openmbot_power->chassis_mv, openmbot_power->usb_link_age_s, openmbot_power->operating_state, openmbot_power->supply, openmbot_power->chassis, openmbot_power->usb, openmbot_power->battery_level, openmbot_power->battery_percent, openmbot_power->confidence, openmbot_power->flags, openmbot_power->getter_mask, openmbot_power->getter_raw);
#else
    _mav_finalize_message_chan_send(chan, MAVLINK_MSG_ID_OPENMBOT_POWER, (const char *)openmbot_power, MAVLINK_MSG_ID_OPENMBOT_POWER_MIN_LEN, MAVLINK_MSG_ID_OPENMBOT_POWER_LEN, MAVLINK_MSG_ID_OPENMBOT_POWER_CRC);
#endif
}

#if MAVLINK_MSG_ID_OPENMBOT_POWER_LEN <= MAVLINK_MAX_PAYLOAD_LEN
/*
  This variant of _send() can be used to save stack space by reusing
  memory from the receive buffer.  The caller provides a
  mavlink_message_t which is the size of a full mavlink message. This
  is usually the receive buffer for the channel, and allows a reply to an
  incoming message with minimum stack space usage.
 */
static inline void mavlink_msg_openmbot_power_send_buf(mavlink_message_t *msgbuf, mavlink_channel_t chan,  uint32_t time_boot_ms, uint32_t evidence, uint32_t conflicts, uint32_t since_ms, uint16_t battery_mv, int16_t trend_mv_min, int16_t chassis_mv, uint16_t usb_link_age_s, uint8_t operating_state, uint8_t supply, uint8_t chassis, uint8_t usb, uint8_t battery_level, uint8_t battery_percent, uint8_t confidence, uint8_t flags, uint8_t getter_mask, const uint8_t *getter_raw)
{
#if MAVLINK_NEED_BYTE_SWAP || !MAVLINK_ALIGNED_FIELDS
    char *buf = (char *)msgbuf;
    _mav_put_uint32_t(buf, 0, time_boot_ms);
    _mav_put_uint32_t(buf, 4, evidence);
    _mav_put_uint32_t(buf, 8, conflicts);
    _mav_put_uint32_t(buf, 12, since_ms);
    _mav_put_uint16_t(buf, 16, battery_mv);
    _mav_put_int16_t(buf, 18, trend_mv_min);
    _mav_put_int16_t(buf, 20, chassis_mv);
    _mav_put_uint16_t(buf, 22, usb_link_age_s);
    _mav_put_uint8_t(buf, 24, operating_state);
    _mav_put_uint8_t(buf, 25, supply);
    _mav_put_uint8_t(buf, 26, chassis);
    _mav_put_uint8_t(buf, 27, usb);
    _mav_put_uint8_t(buf, 28, battery_level);
    _mav_put_uint8_t(buf, 29, battery_percent);
    _mav_put_uint8_t(buf, 30, confidence);
    _mav_put_uint8_t(buf, 31, flags);
    _mav_put_uint8_t(buf, 32, getter_mask);
    _mav_put_uint8_t_array(buf, 33, getter_raw, 8);
    _mav_finalize_message_chan_send(chan, MAVLINK_MSG_ID_OPENMBOT_POWER, buf, MAVLINK_MSG_ID_OPENMBOT_POWER_MIN_LEN, MAVLINK_MSG_ID_OPENMBOT_POWER_LEN, MAVLINK_MSG_ID_OPENMBOT_POWER_CRC);
#else
    mavlink_openmbot_power_t *packet = (mavlink_openmbot_power_t *)msgbuf;
    packet->time_boot_ms = time_boot_ms;
    packet->evidence = evidence;
    packet->conflicts = conflicts;
    packet->since_ms = since_ms;
    packet->battery_mv = battery_mv;
    packet->trend_mv_min = trend_mv_min;
    packet->chassis_mv = chassis_mv;
    packet->usb_link_age_s = usb_link_age_s;
    packet->operating_state = operating_state;
    packet->supply = supply;
    packet->chassis = chassis;
    packet->usb = usb;
    packet->battery_level = battery_level;
    packet->battery_percent = battery_percent;
    packet->confidence = confidence;
    packet->flags = flags;
    packet->getter_mask = getter_mask;
    mav_array_memcpy(packet->getter_raw, getter_raw, sizeof(uint8_t)*8);
    _mav_finalize_message_chan_send(chan, MAVLINK_MSG_ID_OPENMBOT_POWER, (const char *)packet, MAVLINK_MSG_ID_OPENMBOT_POWER_MIN_LEN, MAVLINK_MSG_ID_OPENMBOT_POWER_LEN, MAVLINK_MSG_ID_OPENMBOT_POWER_CRC);
#endif
}
#endif

#endif

// MESSAGE OPENMBOT_POWER UNPACKING


/**
 * @brief Get field time_boot_ms from openmbot_power message
 *
 * @return [ms] Robot clock (esp_timer).
 */
static inline uint32_t mavlink_msg_openmbot_power_get_time_boot_ms(const mavlink_message_t* msg)
{
    return _MAV_RETURN_uint32_t(msg,  0);
}

/**
 * @brief Get field evidence from openmbot_power message
 *
 * @return  Signals supporting the state: bit0 GPIO33 chassis sense, 1 getter 117, 2 getter 118, 3 mBuild modules, 4 getter 119, 5 getter 120, 6 battery fresh, 7 voltage rising, 8 voltage falling, 9 voltage above 4.2 V, 10 running with chassis off (USB must supply), 11 USB Link traffic, 12 shield fault.
 */
static inline uint32_t mavlink_msg_openmbot_power_get_evidence(const mavlink_message_t* msg)
{
    return _MAV_RETURN_uint32_t(msg,  4);
}

/**
 * @brief Get field conflicts from openmbot_power message
 *
 * @return  Signals that disagree with the verdict (same bits as evidence); bit16 charge getters disagree with each other or with the voltage trend.
 */
static inline uint32_t mavlink_msg_openmbot_power_get_conflicts(const mavlink_message_t* msg)
{
    return _MAV_RETURN_uint32_t(msg,  8);
}

/**
 * @brief Get field since_ms from openmbot_power message
 *
 * @return [ms] Robot clock at which operating_state last changed.
 */
static inline uint32_t mavlink_msg_openmbot_power_get_since_ms(const mavlink_message_t* msg)
{
    return _MAV_RETURN_uint32_t(msg,  12);
}

/**
 * @brief Get field battery_mv from openmbot_power message
 *
 * @return [mV] Battery voltage (fresh and plausible only), 65535 = unknown.
 */
static inline uint16_t mavlink_msg_openmbot_power_get_battery_mv(const mavlink_message_t* msg)
{
    return _MAV_RETURN_uint16_t(msg,  16);
}

/**
 * @brief Get field trend_mv_min from openmbot_power message
 *
 * @return [mV] Battery voltage trend per minute over the window; 32767 = not yet known.
 */
static inline int16_t mavlink_msg_openmbot_power_get_trend_mv_min(const mavlink_message_t* msg)
{
    return _MAV_RETURN_int16_t(msg,  18);
}

/**
 * @brief Get field chassis_mv from openmbot_power message
 *
 * @return [mV] Chassis-rail sense (GPIO33), -1 = unknown.
 */
static inline int16_t mavlink_msg_openmbot_power_get_chassis_mv(const mavlink_message_t* msg)
{
    return _MAV_RETURN_int16_t(msg,  20);
}

/**
 * @brief Get field usb_link_age_s from openmbot_power message
 *
 * @return [s] Seconds since the last Link frame on UART0, 65535 = never.
 */
static inline uint16_t mavlink_msg_openmbot_power_get_usb_link_age_s(const mavlink_message_t* msg)
{
    return _MAV_RETURN_uint16_t(msg,  22);
}

/**
 * @brief Get field operating_state from openmbot_power message
 *
 * @return  0 unknown, 1 usb_only_chassis_off, 2 on_battery, 3 on_usb_charging, 4 on_usb_full, 5 battery_low, 6 battery_critical, 7 shield_fault.
 */
static inline uint8_t mavlink_msg_openmbot_power_get_operating_state(const mavlink_message_t* msg)
{
    return _MAV_RETURN_uint8_t(msg,  24);
}

/**
 * @brief Get field supply from openmbot_power message
 *
 * @return  0 unknown, 1 battery, 2 usb_charging, 3 usb_full.
 */
static inline uint8_t mavlink_msg_openmbot_power_get_supply(const mavlink_message_t* msg)
{
    return _MAV_RETURN_uint8_t(msg,  25);
}

/**
 * @brief Get field chassis from openmbot_power message
 *
 * @return  0 unknown, 1 on, 2 off.
 */
static inline uint8_t mavlink_msg_openmbot_power_get_chassis(const mavlink_message_t* msg)
{
    return _MAV_RETURN_uint8_t(msg,  26);
}

/**
 * @brief Get field usb from openmbot_power message
 *
 * @return  0 none, 1 power_only (a charger or an idle computer), 2 host_active (Link traffic on UART0), 3 unknown.
 */
static inline uint8_t mavlink_msg_openmbot_power_get_usb(const mavlink_message_t* msg)
{
    return _MAV_RETURN_uint8_t(msg,  27);
}

/**
 * @brief Get field battery_level from openmbot_power message
 *
 * @return  0 unknown, 1 full, 2 ok, 3 low (below 3.6 V), 4 critical (below 3.4 V).
 */
static inline uint8_t mavlink_msg_openmbot_power_get_battery_level(const mavlink_message_t* msg)
{
    return _MAV_RETURN_uint8_t(msg,  28);
}

/**
 * @brief Get field battery_percent from openmbot_power message
 *
 * @return [%] 0..100 over 3.3..4.2 V, 255 = unknown.
 */
static inline uint8_t mavlink_msg_openmbot_power_get_battery_percent(const mavlink_message_t* msg)
{
    return _MAV_RETURN_uint8_t(msg,  29);
}

/**
 * @brief Get field confidence from openmbot_power message
 *
 * @return [%] How well the evidence supports the verdict, 0..100.
 */
static inline uint8_t mavlink_msg_openmbot_power_get_confidence(const mavlink_message_t* msg)
{
    return _MAV_RETURN_uint8_t(msg,  30);
}

/**
 * @brief Get field flags from openmbot_power message
 *
 * @return  bit0 chassis signals disagree, bit1 trend valid, bit2 motion refused: chassis off, bit3 motion refused: battery critical.
 */
static inline uint8_t mavlink_msg_openmbot_power_get_flags(const mavlink_message_t* msg)
{
    return _MAV_RETURN_uint8_t(msg,  31);
}

/**
 * @brief Get field getter_mask from openmbot_power message
 *
 * @return  Bit n set when getter_raw[n] holds a reply received within the last 5 s.
 */
static inline uint8_t mavlink_msg_openmbot_power_get_getter_mask(const mavlink_message_t* msg)
{
    return _MAV_RETURN_uint8_t(msg,  32);
}

/**
 * @brief Get field getter_raw from openmbot_power message
 *
 * @return  Raw shield (block 1, 0x6707) getter payload bytes: 117, 118, 119, 120, 121, then the three bytes of 123.
 */
static inline uint16_t mavlink_msg_openmbot_power_get_getter_raw(const mavlink_message_t* msg, uint8_t *getter_raw)
{
    return _MAV_RETURN_uint8_t_array(msg, getter_raw, 8,  33);
}

/**
 * @brief Decode a openmbot_power message into a struct
 *
 * @param msg The message to decode
 * @param openmbot_power C-struct to decode the message contents into
 */
static inline void mavlink_msg_openmbot_power_decode(const mavlink_message_t* msg, mavlink_openmbot_power_t* openmbot_power)
{
#if MAVLINK_NEED_BYTE_SWAP || !MAVLINK_ALIGNED_FIELDS
    openmbot_power->time_boot_ms = mavlink_msg_openmbot_power_get_time_boot_ms(msg);
    openmbot_power->evidence = mavlink_msg_openmbot_power_get_evidence(msg);
    openmbot_power->conflicts = mavlink_msg_openmbot_power_get_conflicts(msg);
    openmbot_power->since_ms = mavlink_msg_openmbot_power_get_since_ms(msg);
    openmbot_power->battery_mv = mavlink_msg_openmbot_power_get_battery_mv(msg);
    openmbot_power->trend_mv_min = mavlink_msg_openmbot_power_get_trend_mv_min(msg);
    openmbot_power->chassis_mv = mavlink_msg_openmbot_power_get_chassis_mv(msg);
    openmbot_power->usb_link_age_s = mavlink_msg_openmbot_power_get_usb_link_age_s(msg);
    openmbot_power->operating_state = mavlink_msg_openmbot_power_get_operating_state(msg);
    openmbot_power->supply = mavlink_msg_openmbot_power_get_supply(msg);
    openmbot_power->chassis = mavlink_msg_openmbot_power_get_chassis(msg);
    openmbot_power->usb = mavlink_msg_openmbot_power_get_usb(msg);
    openmbot_power->battery_level = mavlink_msg_openmbot_power_get_battery_level(msg);
    openmbot_power->battery_percent = mavlink_msg_openmbot_power_get_battery_percent(msg);
    openmbot_power->confidence = mavlink_msg_openmbot_power_get_confidence(msg);
    openmbot_power->flags = mavlink_msg_openmbot_power_get_flags(msg);
    openmbot_power->getter_mask = mavlink_msg_openmbot_power_get_getter_mask(msg);
    mavlink_msg_openmbot_power_get_getter_raw(msg, openmbot_power->getter_raw);
#else
        uint8_t len = msg->len < MAVLINK_MSG_ID_OPENMBOT_POWER_LEN? msg->len : MAVLINK_MSG_ID_OPENMBOT_POWER_LEN;
        memset(openmbot_power, 0, MAVLINK_MSG_ID_OPENMBOT_POWER_LEN);
    memcpy(openmbot_power, _MAV_PAYLOAD(msg), len);
#endif
}
