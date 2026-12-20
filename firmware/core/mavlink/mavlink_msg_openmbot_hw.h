#pragma once
// MESSAGE OPENMBOT_HW PACKING

#include <stdint.h>

#define MAVLINK_MSG_ID_OPENMBOT_HW 42150


typedef struct __mavlink_openmbot_hw_t {
 uint32_t time_boot_ms; /*< [ms] Robot clock (esp_timer).*/
 uint32_t reset_ok_mask; /*<  Last reset record: bit n set when step n completed (hw_step_t order: motors_stop, mbuild, motors_engage, imu, expander_58, expander_5b, lcd, audio, mic_adc, radio, restart).*/
 uint32_t reset_failed_mask; /*<  Last reset record: bit n set when step n failed. Both masks 0 with reset_level 0 = no reset record.*/
 uint32_t shield_since_ms; /*< [ms] Robot clock at which shield_state last changed.*/
 int16_t chassis_mv; /*< [mV] Chassis-rail sense (uncalibrated ADC1 reading), -1 = unknown.*/
 uint16_t cpu_mhz; /*< [MHz] Current CPU frequency.*/
 uint8_t shield_state; /*<  0 ok, 1 silent, 2 answering_but_unpowered, 3 chassis_off.*/
 uint8_t shield_flags; /*<  bit0 needs_power_cycle (unplug USB, chassis off 10 s, on), bit1 chassis sense used by the classifier, bit2 chassis sense valid, bit3 reset running.*/
 uint8_t shield_attempts; /*<  Enumeration attempts since the shield state went bad.*/
 uint8_t reset_level; /*<  Level of the last reset record (1 reboot, 3 full); 0 = none.*/
 uint8_t reset_seq; /*<  Reset counter of the last record (since power-on).*/
 uint8_t power_level; /*<  Power manager level: 0 active, 1 idle, 2 standby, 3 deep.*/
 uint8_t periph_actual[12]; /*<  Real state per peripheral (index = periph_id_t: lcd_backlight, lcd_panel, leds, imu, sonar, color, audio, mic, bluetooth, wifi, cpu): 0 off, 1 on, 2 reduced, 3 unknown.*/
 uint8_t periph_mode[12]; /*<  Mode per peripheral: 0 auto, 1 on, 2 off.*/
} mavlink_openmbot_hw_t;

#define MAVLINK_MSG_ID_OPENMBOT_HW_LEN 50
#define MAVLINK_MSG_ID_OPENMBOT_HW_MIN_LEN 50
#define MAVLINK_MSG_ID_42150_LEN 50
#define MAVLINK_MSG_ID_42150_MIN_LEN 50

#define MAVLINK_MSG_ID_OPENMBOT_HW_CRC 165
#define MAVLINK_MSG_ID_42150_CRC 165

#define MAVLINK_MSG_OPENMBOT_HW_FIELD_PERIPH_ACTUAL_LEN 12
#define MAVLINK_MSG_OPENMBOT_HW_FIELD_PERIPH_MODE_LEN 12

#if MAVLINK_COMMAND_24BIT
#define MAVLINK_MESSAGE_INFO_OPENMBOT_HW { \
    42150, \
    "OPENMBOT_HW", \
    14, \
    {  { "time_boot_ms", NULL, MAVLINK_TYPE_UINT32_T, 0, 0, offsetof(mavlink_openmbot_hw_t, time_boot_ms) }, \
         { "reset_ok_mask", NULL, MAVLINK_TYPE_UINT32_T, 0, 4, offsetof(mavlink_openmbot_hw_t, reset_ok_mask) }, \
         { "reset_failed_mask", NULL, MAVLINK_TYPE_UINT32_T, 0, 8, offsetof(mavlink_openmbot_hw_t, reset_failed_mask) }, \
         { "shield_since_ms", NULL, MAVLINK_TYPE_UINT32_T, 0, 12, offsetof(mavlink_openmbot_hw_t, shield_since_ms) }, \
         { "chassis_mv", NULL, MAVLINK_TYPE_INT16_T, 0, 16, offsetof(mavlink_openmbot_hw_t, chassis_mv) }, \
         { "cpu_mhz", NULL, MAVLINK_TYPE_UINT16_T, 0, 18, offsetof(mavlink_openmbot_hw_t, cpu_mhz) }, \
         { "shield_state", NULL, MAVLINK_TYPE_UINT8_T, 0, 20, offsetof(mavlink_openmbot_hw_t, shield_state) }, \
         { "shield_flags", NULL, MAVLINK_TYPE_UINT8_T, 0, 21, offsetof(mavlink_openmbot_hw_t, shield_flags) }, \
         { "shield_attempts", NULL, MAVLINK_TYPE_UINT8_T, 0, 22, offsetof(mavlink_openmbot_hw_t, shield_attempts) }, \
         { "reset_level", NULL, MAVLINK_TYPE_UINT8_T, 0, 23, offsetof(mavlink_openmbot_hw_t, reset_level) }, \
         { "reset_seq", NULL, MAVLINK_TYPE_UINT8_T, 0, 24, offsetof(mavlink_openmbot_hw_t, reset_seq) }, \
         { "power_level", NULL, MAVLINK_TYPE_UINT8_T, 0, 25, offsetof(mavlink_openmbot_hw_t, power_level) }, \
         { "periph_actual", NULL, MAVLINK_TYPE_UINT8_T, 12, 26, offsetof(mavlink_openmbot_hw_t, periph_actual) }, \
         { "periph_mode", NULL, MAVLINK_TYPE_UINT8_T, 12, 38, offsetof(mavlink_openmbot_hw_t, periph_mode) }, \
         } \
}
#else
#define MAVLINK_MESSAGE_INFO_OPENMBOT_HW { \
    "OPENMBOT_HW", \
    14, \
    {  { "time_boot_ms", NULL, MAVLINK_TYPE_UINT32_T, 0, 0, offsetof(mavlink_openmbot_hw_t, time_boot_ms) }, \
         { "reset_ok_mask", NULL, MAVLINK_TYPE_UINT32_T, 0, 4, offsetof(mavlink_openmbot_hw_t, reset_ok_mask) }, \
         { "reset_failed_mask", NULL, MAVLINK_TYPE_UINT32_T, 0, 8, offsetof(mavlink_openmbot_hw_t, reset_failed_mask) }, \
         { "shield_since_ms", NULL, MAVLINK_TYPE_UINT32_T, 0, 12, offsetof(mavlink_openmbot_hw_t, shield_since_ms) }, \
         { "chassis_mv", NULL, MAVLINK_TYPE_INT16_T, 0, 16, offsetof(mavlink_openmbot_hw_t, chassis_mv) }, \
         { "cpu_mhz", NULL, MAVLINK_TYPE_UINT16_T, 0, 18, offsetof(mavlink_openmbot_hw_t, cpu_mhz) }, \
         { "shield_state", NULL, MAVLINK_TYPE_UINT8_T, 0, 20, offsetof(mavlink_openmbot_hw_t, shield_state) }, \
         { "shield_flags", NULL, MAVLINK_TYPE_UINT8_T, 0, 21, offsetof(mavlink_openmbot_hw_t, shield_flags) }, \
         { "shield_attempts", NULL, MAVLINK_TYPE_UINT8_T, 0, 22, offsetof(mavlink_openmbot_hw_t, shield_attempts) }, \
         { "reset_level", NULL, MAVLINK_TYPE_UINT8_T, 0, 23, offsetof(mavlink_openmbot_hw_t, reset_level) }, \
         { "reset_seq", NULL, MAVLINK_TYPE_UINT8_T, 0, 24, offsetof(mavlink_openmbot_hw_t, reset_seq) }, \
         { "power_level", NULL, MAVLINK_TYPE_UINT8_T, 0, 25, offsetof(mavlink_openmbot_hw_t, power_level) }, \
         { "periph_actual", NULL, MAVLINK_TYPE_UINT8_T, 12, 26, offsetof(mavlink_openmbot_hw_t, periph_actual) }, \
         { "periph_mode", NULL, MAVLINK_TYPE_UINT8_T, 12, 38, offsetof(mavlink_openmbot_hw_t, periph_mode) }, \
         } \
}
#endif

/**
 * @brief Pack a openmbot_hw message
 * @param system_id ID of this system
 * @param component_id ID of this component (e.g. 200 for IMU)
 * @param msg The MAVLink message to compress the data into
 *
 * @param time_boot_ms [ms] Robot clock (esp_timer).
 * @param reset_ok_mask  Last reset record: bit n set when step n completed (hw_step_t order: motors_stop, mbuild, motors_engage, imu, expander_58, expander_5b, lcd, audio, mic_adc, radio, restart).
 * @param reset_failed_mask  Last reset record: bit n set when step n failed. Both masks 0 with reset_level 0 = no reset record.
 * @param shield_since_ms [ms] Robot clock at which shield_state last changed.
 * @param chassis_mv [mV] Chassis-rail sense (uncalibrated ADC1 reading), -1 = unknown.
 * @param cpu_mhz [MHz] Current CPU frequency.
 * @param shield_state  0 ok, 1 silent, 2 answering_but_unpowered, 3 chassis_off.
 * @param shield_flags  bit0 needs_power_cycle (unplug USB, chassis off 10 s, on), bit1 chassis sense used by the classifier, bit2 chassis sense valid, bit3 reset running.
 * @param shield_attempts  Enumeration attempts since the shield state went bad.
 * @param reset_level  Level of the last reset record (1 reboot, 3 full); 0 = none.
 * @param reset_seq  Reset counter of the last record (since power-on).
 * @param power_level  Power manager level: 0 active, 1 idle, 2 standby, 3 deep.
 * @param periph_actual  Real state per peripheral (index = periph_id_t: lcd_backlight, lcd_panel, leds, imu, sonar, color, audio, mic, bluetooth, wifi, cpu): 0 off, 1 on, 2 reduced, 3 unknown.
 * @param periph_mode  Mode per peripheral: 0 auto, 1 on, 2 off.
 * @return length of the message in bytes (excluding serial stream start sign)
 */
static inline uint16_t mavlink_msg_openmbot_hw_pack(uint8_t system_id, uint8_t component_id, mavlink_message_t* msg,
                               uint32_t time_boot_ms, uint32_t reset_ok_mask, uint32_t reset_failed_mask, uint32_t shield_since_ms, int16_t chassis_mv, uint16_t cpu_mhz, uint8_t shield_state, uint8_t shield_flags, uint8_t shield_attempts, uint8_t reset_level, uint8_t reset_seq, uint8_t power_level, const uint8_t *periph_actual, const uint8_t *periph_mode)
{
#if MAVLINK_NEED_BYTE_SWAP || !MAVLINK_ALIGNED_FIELDS
    char buf[MAVLINK_MSG_ID_OPENMBOT_HW_LEN];
    _mav_put_uint32_t(buf, 0, time_boot_ms);
    _mav_put_uint32_t(buf, 4, reset_ok_mask);
    _mav_put_uint32_t(buf, 8, reset_failed_mask);
    _mav_put_uint32_t(buf, 12, shield_since_ms);
    _mav_put_int16_t(buf, 16, chassis_mv);
    _mav_put_uint16_t(buf, 18, cpu_mhz);
    _mav_put_uint8_t(buf, 20, shield_state);
    _mav_put_uint8_t(buf, 21, shield_flags);
    _mav_put_uint8_t(buf, 22, shield_attempts);
    _mav_put_uint8_t(buf, 23, reset_level);
    _mav_put_uint8_t(buf, 24, reset_seq);
    _mav_put_uint8_t(buf, 25, power_level);
    _mav_put_uint8_t_array(buf, 26, periph_actual, 12);
    _mav_put_uint8_t_array(buf, 38, periph_mode, 12);
        memcpy(_MAV_PAYLOAD_NON_CONST(msg), buf, MAVLINK_MSG_ID_OPENMBOT_HW_LEN);
#else
    mavlink_openmbot_hw_t packet;
    packet.time_boot_ms = time_boot_ms;
    packet.reset_ok_mask = reset_ok_mask;
    packet.reset_failed_mask = reset_failed_mask;
    packet.shield_since_ms = shield_since_ms;
    packet.chassis_mv = chassis_mv;
    packet.cpu_mhz = cpu_mhz;
    packet.shield_state = shield_state;
    packet.shield_flags = shield_flags;
    packet.shield_attempts = shield_attempts;
    packet.reset_level = reset_level;
    packet.reset_seq = reset_seq;
    packet.power_level = power_level;
    mav_array_memcpy(packet.periph_actual, periph_actual, sizeof(uint8_t)*12);
    mav_array_memcpy(packet.periph_mode, periph_mode, sizeof(uint8_t)*12);
        memcpy(_MAV_PAYLOAD_NON_CONST(msg), &packet, MAVLINK_MSG_ID_OPENMBOT_HW_LEN);
#endif

    msg->msgid = MAVLINK_MSG_ID_OPENMBOT_HW;
    return mavlink_finalize_message(msg, system_id, component_id, MAVLINK_MSG_ID_OPENMBOT_HW_MIN_LEN, MAVLINK_MSG_ID_OPENMBOT_HW_LEN, MAVLINK_MSG_ID_OPENMBOT_HW_CRC);
}

/**
 * @brief Pack a openmbot_hw message
 * @param system_id ID of this system
 * @param component_id ID of this component (e.g. 200 for IMU)
 * @param status MAVLink status structure
 * @param msg The MAVLink message to compress the data into
 *
 * @param time_boot_ms [ms] Robot clock (esp_timer).
 * @param reset_ok_mask  Last reset record: bit n set when step n completed (hw_step_t order: motors_stop, mbuild, motors_engage, imu, expander_58, expander_5b, lcd, audio, mic_adc, radio, restart).
 * @param reset_failed_mask  Last reset record: bit n set when step n failed. Both masks 0 with reset_level 0 = no reset record.
 * @param shield_since_ms [ms] Robot clock at which shield_state last changed.
 * @param chassis_mv [mV] Chassis-rail sense (uncalibrated ADC1 reading), -1 = unknown.
 * @param cpu_mhz [MHz] Current CPU frequency.
 * @param shield_state  0 ok, 1 silent, 2 answering_but_unpowered, 3 chassis_off.
 * @param shield_flags  bit0 needs_power_cycle (unplug USB, chassis off 10 s, on), bit1 chassis sense used by the classifier, bit2 chassis sense valid, bit3 reset running.
 * @param shield_attempts  Enumeration attempts since the shield state went bad.
 * @param reset_level  Level of the last reset record (1 reboot, 3 full); 0 = none.
 * @param reset_seq  Reset counter of the last record (since power-on).
 * @param power_level  Power manager level: 0 active, 1 idle, 2 standby, 3 deep.
 * @param periph_actual  Real state per peripheral (index = periph_id_t: lcd_backlight, lcd_panel, leds, imu, sonar, color, audio, mic, bluetooth, wifi, cpu): 0 off, 1 on, 2 reduced, 3 unknown.
 * @param periph_mode  Mode per peripheral: 0 auto, 1 on, 2 off.
 * @return length of the message in bytes (excluding serial stream start sign)
 */
static inline uint16_t mavlink_msg_openmbot_hw_pack_status(uint8_t system_id, uint8_t component_id, mavlink_status_t *_status, mavlink_message_t* msg,
                               uint32_t time_boot_ms, uint32_t reset_ok_mask, uint32_t reset_failed_mask, uint32_t shield_since_ms, int16_t chassis_mv, uint16_t cpu_mhz, uint8_t shield_state, uint8_t shield_flags, uint8_t shield_attempts, uint8_t reset_level, uint8_t reset_seq, uint8_t power_level, const uint8_t *periph_actual, const uint8_t *periph_mode)
{
#if MAVLINK_NEED_BYTE_SWAP || !MAVLINK_ALIGNED_FIELDS
    char buf[MAVLINK_MSG_ID_OPENMBOT_HW_LEN];
    _mav_put_uint32_t(buf, 0, time_boot_ms);
    _mav_put_uint32_t(buf, 4, reset_ok_mask);
    _mav_put_uint32_t(buf, 8, reset_failed_mask);
    _mav_put_uint32_t(buf, 12, shield_since_ms);
    _mav_put_int16_t(buf, 16, chassis_mv);
    _mav_put_uint16_t(buf, 18, cpu_mhz);
    _mav_put_uint8_t(buf, 20, shield_state);
    _mav_put_uint8_t(buf, 21, shield_flags);
    _mav_put_uint8_t(buf, 22, shield_attempts);
    _mav_put_uint8_t(buf, 23, reset_level);
    _mav_put_uint8_t(buf, 24, reset_seq);
    _mav_put_uint8_t(buf, 25, power_level);
    _mav_put_uint8_t_array(buf, 26, periph_actual, 12);
    _mav_put_uint8_t_array(buf, 38, periph_mode, 12);
        memcpy(_MAV_PAYLOAD_NON_CONST(msg), buf, MAVLINK_MSG_ID_OPENMBOT_HW_LEN);
#else
    mavlink_openmbot_hw_t packet;
    packet.time_boot_ms = time_boot_ms;
    packet.reset_ok_mask = reset_ok_mask;
    packet.reset_failed_mask = reset_failed_mask;
    packet.shield_since_ms = shield_since_ms;
    packet.chassis_mv = chassis_mv;
    packet.cpu_mhz = cpu_mhz;
    packet.shield_state = shield_state;
    packet.shield_flags = shield_flags;
    packet.shield_attempts = shield_attempts;
    packet.reset_level = reset_level;
    packet.reset_seq = reset_seq;
    packet.power_level = power_level;
    mav_array_memcpy(packet.periph_actual, periph_actual, sizeof(uint8_t)*12);
    mav_array_memcpy(packet.periph_mode, periph_mode, sizeof(uint8_t)*12);
        memcpy(_MAV_PAYLOAD_NON_CONST(msg), &packet, MAVLINK_MSG_ID_OPENMBOT_HW_LEN);
#endif

    msg->msgid = MAVLINK_MSG_ID_OPENMBOT_HW;
#if MAVLINK_CRC_EXTRA
    return mavlink_finalize_message_buffer(msg, system_id, component_id, _status, MAVLINK_MSG_ID_OPENMBOT_HW_MIN_LEN, MAVLINK_MSG_ID_OPENMBOT_HW_LEN, MAVLINK_MSG_ID_OPENMBOT_HW_CRC);
#else
    return mavlink_finalize_message_buffer(msg, system_id, component_id, _status, MAVLINK_MSG_ID_OPENMBOT_HW_MIN_LEN, MAVLINK_MSG_ID_OPENMBOT_HW_LEN);
#endif
}

/**
 * @brief Pack a openmbot_hw message on a channel
 * @param system_id ID of this system
 * @param component_id ID of this component (e.g. 200 for IMU)
 * @param chan The MAVLink channel this message will be sent over
 * @param msg The MAVLink message to compress the data into
 * @param time_boot_ms [ms] Robot clock (esp_timer).
 * @param reset_ok_mask  Last reset record: bit n set when step n completed (hw_step_t order: motors_stop, mbuild, motors_engage, imu, expander_58, expander_5b, lcd, audio, mic_adc, radio, restart).
 * @param reset_failed_mask  Last reset record: bit n set when step n failed. Both masks 0 with reset_level 0 = no reset record.
 * @param shield_since_ms [ms] Robot clock at which shield_state last changed.
 * @param chassis_mv [mV] Chassis-rail sense (uncalibrated ADC1 reading), -1 = unknown.
 * @param cpu_mhz [MHz] Current CPU frequency.
 * @param shield_state  0 ok, 1 silent, 2 answering_but_unpowered, 3 chassis_off.
 * @param shield_flags  bit0 needs_power_cycle (unplug USB, chassis off 10 s, on), bit1 chassis sense used by the classifier, bit2 chassis sense valid, bit3 reset running.
 * @param shield_attempts  Enumeration attempts since the shield state went bad.
 * @param reset_level  Level of the last reset record (1 reboot, 3 full); 0 = none.
 * @param reset_seq  Reset counter of the last record (since power-on).
 * @param power_level  Power manager level: 0 active, 1 idle, 2 standby, 3 deep.
 * @param periph_actual  Real state per peripheral (index = periph_id_t: lcd_backlight, lcd_panel, leds, imu, sonar, color, audio, mic, bluetooth, wifi, cpu): 0 off, 1 on, 2 reduced, 3 unknown.
 * @param periph_mode  Mode per peripheral: 0 auto, 1 on, 2 off.
 * @return length of the message in bytes (excluding serial stream start sign)
 */
static inline uint16_t mavlink_msg_openmbot_hw_pack_chan(uint8_t system_id, uint8_t component_id, uint8_t chan,
                               mavlink_message_t* msg,
                                   uint32_t time_boot_ms,uint32_t reset_ok_mask,uint32_t reset_failed_mask,uint32_t shield_since_ms,int16_t chassis_mv,uint16_t cpu_mhz,uint8_t shield_state,uint8_t shield_flags,uint8_t shield_attempts,uint8_t reset_level,uint8_t reset_seq,uint8_t power_level,const uint8_t *periph_actual,const uint8_t *periph_mode)
{
#if MAVLINK_NEED_BYTE_SWAP || !MAVLINK_ALIGNED_FIELDS
    char buf[MAVLINK_MSG_ID_OPENMBOT_HW_LEN];
    _mav_put_uint32_t(buf, 0, time_boot_ms);
    _mav_put_uint32_t(buf, 4, reset_ok_mask);
    _mav_put_uint32_t(buf, 8, reset_failed_mask);
    _mav_put_uint32_t(buf, 12, shield_since_ms);
    _mav_put_int16_t(buf, 16, chassis_mv);
    _mav_put_uint16_t(buf, 18, cpu_mhz);
    _mav_put_uint8_t(buf, 20, shield_state);
    _mav_put_uint8_t(buf, 21, shield_flags);
    _mav_put_uint8_t(buf, 22, shield_attempts);
    _mav_put_uint8_t(buf, 23, reset_level);
    _mav_put_uint8_t(buf, 24, reset_seq);
    _mav_put_uint8_t(buf, 25, power_level);
    _mav_put_uint8_t_array(buf, 26, periph_actual, 12);
    _mav_put_uint8_t_array(buf, 38, periph_mode, 12);
        memcpy(_MAV_PAYLOAD_NON_CONST(msg), buf, MAVLINK_MSG_ID_OPENMBOT_HW_LEN);
#else
    mavlink_openmbot_hw_t packet;
    packet.time_boot_ms = time_boot_ms;
    packet.reset_ok_mask = reset_ok_mask;
    packet.reset_failed_mask = reset_failed_mask;
    packet.shield_since_ms = shield_since_ms;
    packet.chassis_mv = chassis_mv;
    packet.cpu_mhz = cpu_mhz;
    packet.shield_state = shield_state;
    packet.shield_flags = shield_flags;
    packet.shield_attempts = shield_attempts;
    packet.reset_level = reset_level;
    packet.reset_seq = reset_seq;
    packet.power_level = power_level;
    mav_array_memcpy(packet.periph_actual, periph_actual, sizeof(uint8_t)*12);
    mav_array_memcpy(packet.periph_mode, periph_mode, sizeof(uint8_t)*12);
        memcpy(_MAV_PAYLOAD_NON_CONST(msg), &packet, MAVLINK_MSG_ID_OPENMBOT_HW_LEN);
#endif

    msg->msgid = MAVLINK_MSG_ID_OPENMBOT_HW;
    return mavlink_finalize_message_chan(msg, system_id, component_id, chan, MAVLINK_MSG_ID_OPENMBOT_HW_MIN_LEN, MAVLINK_MSG_ID_OPENMBOT_HW_LEN, MAVLINK_MSG_ID_OPENMBOT_HW_CRC);
}

/**
 * @brief Encode a openmbot_hw struct
 *
 * @param system_id ID of this system
 * @param component_id ID of this component (e.g. 200 for IMU)
 * @param msg The MAVLink message to compress the data into
 * @param openmbot_hw C-struct to read the message contents from
 */
static inline uint16_t mavlink_msg_openmbot_hw_encode(uint8_t system_id, uint8_t component_id, mavlink_message_t* msg, const mavlink_openmbot_hw_t* openmbot_hw)
{
    return mavlink_msg_openmbot_hw_pack(system_id, component_id, msg, openmbot_hw->time_boot_ms, openmbot_hw->reset_ok_mask, openmbot_hw->reset_failed_mask, openmbot_hw->shield_since_ms, openmbot_hw->chassis_mv, openmbot_hw->cpu_mhz, openmbot_hw->shield_state, openmbot_hw->shield_flags, openmbot_hw->shield_attempts, openmbot_hw->reset_level, openmbot_hw->reset_seq, openmbot_hw->power_level, openmbot_hw->periph_actual, openmbot_hw->periph_mode);
}

/**
 * @brief Encode a openmbot_hw struct on a channel
 *
 * @param system_id ID of this system
 * @param component_id ID of this component (e.g. 200 for IMU)
 * @param chan The MAVLink channel this message will be sent over
 * @param msg The MAVLink message to compress the data into
 * @param openmbot_hw C-struct to read the message contents from
 */
static inline uint16_t mavlink_msg_openmbot_hw_encode_chan(uint8_t system_id, uint8_t component_id, uint8_t chan, mavlink_message_t* msg, const mavlink_openmbot_hw_t* openmbot_hw)
{
    return mavlink_msg_openmbot_hw_pack_chan(system_id, component_id, chan, msg, openmbot_hw->time_boot_ms, openmbot_hw->reset_ok_mask, openmbot_hw->reset_failed_mask, openmbot_hw->shield_since_ms, openmbot_hw->chassis_mv, openmbot_hw->cpu_mhz, openmbot_hw->shield_state, openmbot_hw->shield_flags, openmbot_hw->shield_attempts, openmbot_hw->reset_level, openmbot_hw->reset_seq, openmbot_hw->power_level, openmbot_hw->periph_actual, openmbot_hw->periph_mode);
}

/**
 * @brief Encode a openmbot_hw struct with provided status structure
 *
 * @param system_id ID of this system
 * @param component_id ID of this component (e.g. 200 for IMU)
 * @param status MAVLink status structure
 * @param msg The MAVLink message to compress the data into
 * @param openmbot_hw C-struct to read the message contents from
 */
static inline uint16_t mavlink_msg_openmbot_hw_encode_status(uint8_t system_id, uint8_t component_id, mavlink_status_t* _status, mavlink_message_t* msg, const mavlink_openmbot_hw_t* openmbot_hw)
{
    return mavlink_msg_openmbot_hw_pack_status(system_id, component_id, _status, msg,  openmbot_hw->time_boot_ms, openmbot_hw->reset_ok_mask, openmbot_hw->reset_failed_mask, openmbot_hw->shield_since_ms, openmbot_hw->chassis_mv, openmbot_hw->cpu_mhz, openmbot_hw->shield_state, openmbot_hw->shield_flags, openmbot_hw->shield_attempts, openmbot_hw->reset_level, openmbot_hw->reset_seq, openmbot_hw->power_level, openmbot_hw->periph_actual, openmbot_hw->periph_mode);
}

/**
 * @brief Send a openmbot_hw message
 * @param chan MAVLink channel to send the message
 *
 * @param time_boot_ms [ms] Robot clock (esp_timer).
 * @param reset_ok_mask  Last reset record: bit n set when step n completed (hw_step_t order: motors_stop, mbuild, motors_engage, imu, expander_58, expander_5b, lcd, audio, mic_adc, radio, restart).
 * @param reset_failed_mask  Last reset record: bit n set when step n failed. Both masks 0 with reset_level 0 = no reset record.
 * @param shield_since_ms [ms] Robot clock at which shield_state last changed.
 * @param chassis_mv [mV] Chassis-rail sense (uncalibrated ADC1 reading), -1 = unknown.
 * @param cpu_mhz [MHz] Current CPU frequency.
 * @param shield_state  0 ok, 1 silent, 2 answering_but_unpowered, 3 chassis_off.
 * @param shield_flags  bit0 needs_power_cycle (unplug USB, chassis off 10 s, on), bit1 chassis sense used by the classifier, bit2 chassis sense valid, bit3 reset running.
 * @param shield_attempts  Enumeration attempts since the shield state went bad.
 * @param reset_level  Level of the last reset record (1 reboot, 3 full); 0 = none.
 * @param reset_seq  Reset counter of the last record (since power-on).
 * @param power_level  Power manager level: 0 active, 1 idle, 2 standby, 3 deep.
 * @param periph_actual  Real state per peripheral (index = periph_id_t: lcd_backlight, lcd_panel, leds, imu, sonar, color, audio, mic, bluetooth, wifi, cpu): 0 off, 1 on, 2 reduced, 3 unknown.
 * @param periph_mode  Mode per peripheral: 0 auto, 1 on, 2 off.
 */
#ifdef MAVLINK_USE_CONVENIENCE_FUNCTIONS

static inline void mavlink_msg_openmbot_hw_send(mavlink_channel_t chan, uint32_t time_boot_ms, uint32_t reset_ok_mask, uint32_t reset_failed_mask, uint32_t shield_since_ms, int16_t chassis_mv, uint16_t cpu_mhz, uint8_t shield_state, uint8_t shield_flags, uint8_t shield_attempts, uint8_t reset_level, uint8_t reset_seq, uint8_t power_level, const uint8_t *periph_actual, const uint8_t *periph_mode)
{
#if MAVLINK_NEED_BYTE_SWAP || !MAVLINK_ALIGNED_FIELDS
    char buf[MAVLINK_MSG_ID_OPENMBOT_HW_LEN];
    _mav_put_uint32_t(buf, 0, time_boot_ms);
    _mav_put_uint32_t(buf, 4, reset_ok_mask);
    _mav_put_uint32_t(buf, 8, reset_failed_mask);
    _mav_put_uint32_t(buf, 12, shield_since_ms);
    _mav_put_int16_t(buf, 16, chassis_mv);
    _mav_put_uint16_t(buf, 18, cpu_mhz);
    _mav_put_uint8_t(buf, 20, shield_state);
    _mav_put_uint8_t(buf, 21, shield_flags);
    _mav_put_uint8_t(buf, 22, shield_attempts);
    _mav_put_uint8_t(buf, 23, reset_level);
    _mav_put_uint8_t(buf, 24, reset_seq);
    _mav_put_uint8_t(buf, 25, power_level);
    _mav_put_uint8_t_array(buf, 26, periph_actual, 12);
    _mav_put_uint8_t_array(buf, 38, periph_mode, 12);
    _mav_finalize_message_chan_send(chan, MAVLINK_MSG_ID_OPENMBOT_HW, buf, MAVLINK_MSG_ID_OPENMBOT_HW_MIN_LEN, MAVLINK_MSG_ID_OPENMBOT_HW_LEN, MAVLINK_MSG_ID_OPENMBOT_HW_CRC);
#else
    mavlink_openmbot_hw_t packet;
    packet.time_boot_ms = time_boot_ms;
    packet.reset_ok_mask = reset_ok_mask;
    packet.reset_failed_mask = reset_failed_mask;
    packet.shield_since_ms = shield_since_ms;
    packet.chassis_mv = chassis_mv;
    packet.cpu_mhz = cpu_mhz;
    packet.shield_state = shield_state;
    packet.shield_flags = shield_flags;
    packet.shield_attempts = shield_attempts;
    packet.reset_level = reset_level;
    packet.reset_seq = reset_seq;
    packet.power_level = power_level;
    mav_array_memcpy(packet.periph_actual, periph_actual, sizeof(uint8_t)*12);
    mav_array_memcpy(packet.periph_mode, periph_mode, sizeof(uint8_t)*12);
    _mav_finalize_message_chan_send(chan, MAVLINK_MSG_ID_OPENMBOT_HW, (const char *)&packet, MAVLINK_MSG_ID_OPENMBOT_HW_MIN_LEN, MAVLINK_MSG_ID_OPENMBOT_HW_LEN, MAVLINK_MSG_ID_OPENMBOT_HW_CRC);
#endif
}

/**
 * @brief Send a openmbot_hw message
 * @param chan MAVLink channel to send the message
 * @param struct The MAVLink struct to serialize
 */
static inline void mavlink_msg_openmbot_hw_send_struct(mavlink_channel_t chan, const mavlink_openmbot_hw_t* openmbot_hw)
{
#if MAVLINK_NEED_BYTE_SWAP || !MAVLINK_ALIGNED_FIELDS
    mavlink_msg_openmbot_hw_send(chan, openmbot_hw->time_boot_ms, openmbot_hw->reset_ok_mask, openmbot_hw->reset_failed_mask, openmbot_hw->shield_since_ms, openmbot_hw->chassis_mv, openmbot_hw->cpu_mhz, openmbot_hw->shield_state, openmbot_hw->shield_flags, openmbot_hw->shield_attempts, openmbot_hw->reset_level, openmbot_hw->reset_seq, openmbot_hw->power_level, openmbot_hw->periph_actual, openmbot_hw->periph_mode);
#else
    _mav_finalize_message_chan_send(chan, MAVLINK_MSG_ID_OPENMBOT_HW, (const char *)openmbot_hw, MAVLINK_MSG_ID_OPENMBOT_HW_MIN_LEN, MAVLINK_MSG_ID_OPENMBOT_HW_LEN, MAVLINK_MSG_ID_OPENMBOT_HW_CRC);
#endif
}

#if MAVLINK_MSG_ID_OPENMBOT_HW_LEN <= MAVLINK_MAX_PAYLOAD_LEN
/*
  This variant of _send() can be used to save stack space by reusing
  memory from the receive buffer.  The caller provides a
  mavlink_message_t which is the size of a full mavlink message. This
  is usually the receive buffer for the channel, and allows a reply to an
  incoming message with minimum stack space usage.
 */
static inline void mavlink_msg_openmbot_hw_send_buf(mavlink_message_t *msgbuf, mavlink_channel_t chan,  uint32_t time_boot_ms, uint32_t reset_ok_mask, uint32_t reset_failed_mask, uint32_t shield_since_ms, int16_t chassis_mv, uint16_t cpu_mhz, uint8_t shield_state, uint8_t shield_flags, uint8_t shield_attempts, uint8_t reset_level, uint8_t reset_seq, uint8_t power_level, const uint8_t *periph_actual, const uint8_t *periph_mode)
{
#if MAVLINK_NEED_BYTE_SWAP || !MAVLINK_ALIGNED_FIELDS
    char *buf = (char *)msgbuf;
    _mav_put_uint32_t(buf, 0, time_boot_ms);
    _mav_put_uint32_t(buf, 4, reset_ok_mask);
    _mav_put_uint32_t(buf, 8, reset_failed_mask);
    _mav_put_uint32_t(buf, 12, shield_since_ms);
    _mav_put_int16_t(buf, 16, chassis_mv);
    _mav_put_uint16_t(buf, 18, cpu_mhz);
    _mav_put_uint8_t(buf, 20, shield_state);
    _mav_put_uint8_t(buf, 21, shield_flags);
    _mav_put_uint8_t(buf, 22, shield_attempts);
    _mav_put_uint8_t(buf, 23, reset_level);
    _mav_put_uint8_t(buf, 24, reset_seq);
    _mav_put_uint8_t(buf, 25, power_level);
    _mav_put_uint8_t_array(buf, 26, periph_actual, 12);
    _mav_put_uint8_t_array(buf, 38, periph_mode, 12);
    _mav_finalize_message_chan_send(chan, MAVLINK_MSG_ID_OPENMBOT_HW, buf, MAVLINK_MSG_ID_OPENMBOT_HW_MIN_LEN, MAVLINK_MSG_ID_OPENMBOT_HW_LEN, MAVLINK_MSG_ID_OPENMBOT_HW_CRC);
#else
    mavlink_openmbot_hw_t *packet = (mavlink_openmbot_hw_t *)msgbuf;
    packet->time_boot_ms = time_boot_ms;
    packet->reset_ok_mask = reset_ok_mask;
    packet->reset_failed_mask = reset_failed_mask;
    packet->shield_since_ms = shield_since_ms;
    packet->chassis_mv = chassis_mv;
    packet->cpu_mhz = cpu_mhz;
    packet->shield_state = shield_state;
    packet->shield_flags = shield_flags;
    packet->shield_attempts = shield_attempts;
    packet->reset_level = reset_level;
    packet->reset_seq = reset_seq;
    packet->power_level = power_level;
    mav_array_memcpy(packet->periph_actual, periph_actual, sizeof(uint8_t)*12);
    mav_array_memcpy(packet->periph_mode, periph_mode, sizeof(uint8_t)*12);
    _mav_finalize_message_chan_send(chan, MAVLINK_MSG_ID_OPENMBOT_HW, (const char *)packet, MAVLINK_MSG_ID_OPENMBOT_HW_MIN_LEN, MAVLINK_MSG_ID_OPENMBOT_HW_LEN, MAVLINK_MSG_ID_OPENMBOT_HW_CRC);
#endif
}
#endif

#endif

// MESSAGE OPENMBOT_HW UNPACKING


/**
 * @brief Get field time_boot_ms from openmbot_hw message
 *
 * @return [ms] Robot clock (esp_timer).
 */
static inline uint32_t mavlink_msg_openmbot_hw_get_time_boot_ms(const mavlink_message_t* msg)
{
    return _MAV_RETURN_uint32_t(msg,  0);
}

/**
 * @brief Get field reset_ok_mask from openmbot_hw message
 *
 * @return  Last reset record: bit n set when step n completed (hw_step_t order: motors_stop, mbuild, motors_engage, imu, expander_58, expander_5b, lcd, audio, mic_adc, radio, restart).
 */
static inline uint32_t mavlink_msg_openmbot_hw_get_reset_ok_mask(const mavlink_message_t* msg)
{
    return _MAV_RETURN_uint32_t(msg,  4);
}

/**
 * @brief Get field reset_failed_mask from openmbot_hw message
 *
 * @return  Last reset record: bit n set when step n failed. Both masks 0 with reset_level 0 = no reset record.
 */
static inline uint32_t mavlink_msg_openmbot_hw_get_reset_failed_mask(const mavlink_message_t* msg)
{
    return _MAV_RETURN_uint32_t(msg,  8);
}

/**
 * @brief Get field shield_since_ms from openmbot_hw message
 *
 * @return [ms] Robot clock at which shield_state last changed.
 */
static inline uint32_t mavlink_msg_openmbot_hw_get_shield_since_ms(const mavlink_message_t* msg)
{
    return _MAV_RETURN_uint32_t(msg,  12);
}

/**
 * @brief Get field chassis_mv from openmbot_hw message
 *
 * @return [mV] Chassis-rail sense (uncalibrated ADC1 reading), -1 = unknown.
 */
static inline int16_t mavlink_msg_openmbot_hw_get_chassis_mv(const mavlink_message_t* msg)
{
    return _MAV_RETURN_int16_t(msg,  16);
}

/**
 * @brief Get field cpu_mhz from openmbot_hw message
 *
 * @return [MHz] Current CPU frequency.
 */
static inline uint16_t mavlink_msg_openmbot_hw_get_cpu_mhz(const mavlink_message_t* msg)
{
    return _MAV_RETURN_uint16_t(msg,  18);
}

/**
 * @brief Get field shield_state from openmbot_hw message
 *
 * @return  0 ok, 1 silent, 2 answering_but_unpowered, 3 chassis_off.
 */
static inline uint8_t mavlink_msg_openmbot_hw_get_shield_state(const mavlink_message_t* msg)
{
    return _MAV_RETURN_uint8_t(msg,  20);
}

/**
 * @brief Get field shield_flags from openmbot_hw message
 *
 * @return  bit0 needs_power_cycle (unplug USB, chassis off 10 s, on), bit1 chassis sense used by the classifier, bit2 chassis sense valid, bit3 reset running.
 */
static inline uint8_t mavlink_msg_openmbot_hw_get_shield_flags(const mavlink_message_t* msg)
{
    return _MAV_RETURN_uint8_t(msg,  21);
}

/**
 * @brief Get field shield_attempts from openmbot_hw message
 *
 * @return  Enumeration attempts since the shield state went bad.
 */
static inline uint8_t mavlink_msg_openmbot_hw_get_shield_attempts(const mavlink_message_t* msg)
{
    return _MAV_RETURN_uint8_t(msg,  22);
}

/**
 * @brief Get field reset_level from openmbot_hw message
 *
 * @return  Level of the last reset record (1 reboot, 3 full); 0 = none.
 */
static inline uint8_t mavlink_msg_openmbot_hw_get_reset_level(const mavlink_message_t* msg)
{
    return _MAV_RETURN_uint8_t(msg,  23);
}

/**
 * @brief Get field reset_seq from openmbot_hw message
 *
 * @return  Reset counter of the last record (since power-on).
 */
static inline uint8_t mavlink_msg_openmbot_hw_get_reset_seq(const mavlink_message_t* msg)
{
    return _MAV_RETURN_uint8_t(msg,  24);
}

/**
 * @brief Get field power_level from openmbot_hw message
 *
 * @return  Power manager level: 0 active, 1 idle, 2 standby, 3 deep.
 */
static inline uint8_t mavlink_msg_openmbot_hw_get_power_level(const mavlink_message_t* msg)
{
    return _MAV_RETURN_uint8_t(msg,  25);
}

/**
 * @brief Get field periph_actual from openmbot_hw message
 *
 * @return  Real state per peripheral (index = periph_id_t: lcd_backlight, lcd_panel, leds, imu, sonar, color, audio, mic, bluetooth, wifi, cpu): 0 off, 1 on, 2 reduced, 3 unknown.
 */
static inline uint16_t mavlink_msg_openmbot_hw_get_periph_actual(const mavlink_message_t* msg, uint8_t *periph_actual)
{
    return _MAV_RETURN_uint8_t_array(msg, periph_actual, 12,  26);
}

/**
 * @brief Get field periph_mode from openmbot_hw message
 *
 * @return  Mode per peripheral: 0 auto, 1 on, 2 off.
 */
static inline uint16_t mavlink_msg_openmbot_hw_get_periph_mode(const mavlink_message_t* msg, uint8_t *periph_mode)
{
    return _MAV_RETURN_uint8_t_array(msg, periph_mode, 12,  38);
}

/**
 * @brief Decode a openmbot_hw message into a struct
 *
 * @param msg The message to decode
 * @param openmbot_hw C-struct to decode the message contents into
 */
static inline void mavlink_msg_openmbot_hw_decode(const mavlink_message_t* msg, mavlink_openmbot_hw_t* openmbot_hw)
{
#if MAVLINK_NEED_BYTE_SWAP || !MAVLINK_ALIGNED_FIELDS
    openmbot_hw->time_boot_ms = mavlink_msg_openmbot_hw_get_time_boot_ms(msg);
    openmbot_hw->reset_ok_mask = mavlink_msg_openmbot_hw_get_reset_ok_mask(msg);
    openmbot_hw->reset_failed_mask = mavlink_msg_openmbot_hw_get_reset_failed_mask(msg);
    openmbot_hw->shield_since_ms = mavlink_msg_openmbot_hw_get_shield_since_ms(msg);
    openmbot_hw->chassis_mv = mavlink_msg_openmbot_hw_get_chassis_mv(msg);
    openmbot_hw->cpu_mhz = mavlink_msg_openmbot_hw_get_cpu_mhz(msg);
    openmbot_hw->shield_state = mavlink_msg_openmbot_hw_get_shield_state(msg);
    openmbot_hw->shield_flags = mavlink_msg_openmbot_hw_get_shield_flags(msg);
    openmbot_hw->shield_attempts = mavlink_msg_openmbot_hw_get_shield_attempts(msg);
    openmbot_hw->reset_level = mavlink_msg_openmbot_hw_get_reset_level(msg);
    openmbot_hw->reset_seq = mavlink_msg_openmbot_hw_get_reset_seq(msg);
    openmbot_hw->power_level = mavlink_msg_openmbot_hw_get_power_level(msg);
    mavlink_msg_openmbot_hw_get_periph_actual(msg, openmbot_hw->periph_actual);
    mavlink_msg_openmbot_hw_get_periph_mode(msg, openmbot_hw->periph_mode);
#else
        uint8_t len = msg->len < MAVLINK_MSG_ID_OPENMBOT_HW_LEN? msg->len : MAVLINK_MSG_ID_OPENMBOT_HW_LEN;
        memset(openmbot_hw, 0, MAVLINK_MSG_ID_OPENMBOT_HW_LEN);
    memcpy(openmbot_hw, _MAV_PAYLOAD(msg), len);
#endif
}
