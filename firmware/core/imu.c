/* SPDX-License-Identifier: MIT */

#include "driver/i2c_master.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/idf_additions.h"
#include "freertos/task.h"
#include "py/runtime.h"

#include "imu.h"

enum {
    IMU_ADDRESS = 0x69,
    IMU_ID = 0x2e,
    WHO_AM_I = 0x75,
    STATUS = 0x3a,
    DATA_READY = 1,
    PERIOD_MS = 10,
    RETRY_MS = 100,
    FRESH_US = 30000,
    STACK_BYTES = 3072,
};

_Static_assert(pdMS_TO_TICKS(PERIOD_MS) > 0, "IMU requires at least a 100 Hz RTOS tick");

static imu_sample_t published;
static portMUX_TYPE sample_lock = portMUX_INITIALIZER_UNLOCKED;
static StaticTask_t imu_task;
static StackType_t imu_stack[STACK_BYTES / sizeof(StackType_t)];

static bool configure(i2c_master_dev_handle_t imu) {
    const uint8_t identity_register = WHO_AM_I;
    uint8_t identity;
    if (i2c_master_transmit_receive(imu, &identity_register, 1, &identity, 1, PERIOD_MS) != ESP_OK
            || identity != IMU_ID) {
        return false;
    }

    static const uint8_t settings[][2] = {
        {0x6b, 0x00}, // Leave sleep using the internal clock.
        {0x1a, 0x01}, // Enable filtered 1 kHz sampling.
        {0x19, 0x09}, // Divide by ten for 100 Hz output.
        {0x1b, 0x08}, // Gyroscope range: ±500 degrees/s.
        {0x1c, 0x08}, // Accelerometer range: ±4 g.
    };
    for (size_t i = 0; i < MP_ARRAY_SIZE(settings); ++i) {
        if (i2c_master_transmit(imu, settings[i], sizeof(settings[i]), PERIOD_MS) != ESP_OK) {
            return false;
        }
    }
    return true;
}

static int16_t read_be16(const uint8_t *bytes) {
    int value = ((unsigned)bytes[0] << 8) | bytes[1];
    return value <= INT16_MAX ? value : value - 65536;
}

static void acquire_imu(void *arg) {
    const i2c_master_bus_config_t config = {
        .i2c_port = I2C_NUM_1, .scl_io_num = 18, .sda_io_num = 19,
        .clk_source = I2C_CLK_SRC_DEFAULT, .glitch_ignore_cnt = 7, .flags.enable_internal_pullup = true,
    };
    const i2c_device_config_t device = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7, .device_address = IMU_ADDRESS, .scl_speed_hz = 400000,
    };
    i2c_master_bus_handle_t bus;
    if (i2c_new_master_bus(&config, &bus) != ESP_OK) {
        vTaskDelete(NULL);
        return;
    }
    i2c_master_dev_handle_t imu;
    if (i2c_master_bus_add_device(bus, &device, &imu) != ESP_OK) {
        i2c_del_master_bus(bus);
        vTaskDelete(NULL);
        return;
    }

    imu_sample_t next = {0};
    bool configured = false;
    TickType_t release = xTaskGetTickCount();
    for (;;) {
        if (!configured) {
            configured = configure(imu);
            vTaskDelay(pdMS_TO_TICKS(configured ? PERIOD_MS : RETRY_MS));
            release = xTaskGetTickCount();
            continue;
        }

        // Latch the data-ready state and all axes in one read.
        const uint8_t start_register = STATUS;
        uint8_t data[15];
        const int64_t start = esp_timer_get_time();
        esp_err_t error = i2c_master_transmit_receive(imu, &start_register, 1, data, sizeof(data), PERIOD_MS);
        const int64_t receipt = esp_timer_get_time();
        if (error != ESP_OK || receipt - start >= PERIOD_MS * 1000) {
            next.valid = false;
            configured = false;
        } else if (data[0] & DATA_READY) {
            for (unsigned axis = 0; axis < 3; ++axis) {
                next.acceleration[axis] = read_be16(&data[1 + 2 * axis]) * (9.80665f / 8192.0f);
                next.gyro[axis] = read_be16(&data[9 + 2 * axis]) * (0.01745329252f / 65.5f);
            }
            next.receipt_us = receipt;
            ++next.sequence;
            next.valid = true;
        }

        portENTER_CRITICAL(&sample_lock);
        published = next;
        portEXIT_CRITICAL(&sample_lock);

        if (!configured) {
            vTaskDelay(pdMS_TO_TICKS(RETRY_MS));
        } else if (!xTaskDelayUntil(&release, pdMS_TO_TICKS(PERIOD_MS))) {
            release = xTaskGetTickCount();
        }
    }
}

void openmbot_imu_start(void) {
    xTaskCreateStaticPinnedToCore(acquire_imu, "core_imu", sizeof(imu_stack), NULL, 4,
                                 imu_stack, &imu_task, 0);
}

imu_status_t openmbot_imu_snapshot(imu_sample_t *sample) {
    portENTER_CRITICAL(&sample_lock);
    *sample = published;
    portEXIT_CRITICAL(&sample_lock);
    if (sample->valid && esp_timer_get_time() - sample->receipt_us < FRESH_US) {
        return IMU_FRESH;
    }
    return sample->receipt_us ? IMU_STALE : IMU_UNAVAILABLE;
}

static mp_obj_t vector(const float value[3]) {
    mp_obj_t axes[3];
    for (unsigned i = 0; i < 3; ++i) {
        axes[i] = mp_obj_new_float(value[i]);
    }
    return mp_obj_new_tuple(MP_ARRAY_SIZE(axes), axes);
}

static mp_obj_t imu_read(void) {
    imu_sample_t sample;
    const imu_status_t status = openmbot_imu_snapshot(&sample);
    bool fresh = status == IMU_FRESH;
    mp_obj_t result = mp_obj_new_dict(8);
    #define STORE(key, value) mp_obj_dict_store(result, MP_OBJ_NEW_QSTR(key), (value))
    STORE(MP_QSTR_source, MP_OBJ_NEW_QSTR(MP_QSTR_mpu6887));
    STORE(MP_QSTR_frame, MP_OBJ_NEW_QSTR(MP_QSTR_sensor));
    STORE(MP_QSTR_calibration, MP_OBJ_NEW_QSTR(MP_QSTR_emulated_nominal));
    STORE(MP_QSTR_acceleration_mps2, fresh ? vector(sample.acceleration) : mp_const_none);
    STORE(MP_QSTR_gyro_rad_s, fresh ? vector(sample.gyro) : mp_const_none);
    STORE(MP_QSTR_receipt_us, mp_obj_new_int_from_ll(sample.receipt_us));
    STORE(MP_QSTR_sequence, mp_obj_new_int_from_uint(sample.sequence));
    STORE(MP_QSTR_status, MP_OBJ_NEW_QSTR(fresh ? MP_QSTR_fresh :
                                        status == IMU_STALE ? MP_QSTR_stale : MP_QSTR_unavailable));
    #undef STORE
    return result;
}
static MP_DEFINE_CONST_FUN_OBJ_0(imu_read_obj, imu_read);

static const mp_rom_map_elem_t imu_globals[] = {
    { MP_ROM_QSTR(MP_QSTR___name__), MP_ROM_QSTR(MP_QSTR_native_imu) },
    { MP_ROM_QSTR(MP_QSTR_read), MP_ROM_PTR(&imu_read_obj) },
};
static MP_DEFINE_CONST_DICT(imu_dict, imu_globals);
const mp_obj_module_t native_imu_module = {
    .base = { &mp_type_module },
    .globals = (mp_obj_dict_t *)&imu_dict,
};
MP_REGISTER_MODULE(MP_QSTR_native_imu, native_imu_module);
