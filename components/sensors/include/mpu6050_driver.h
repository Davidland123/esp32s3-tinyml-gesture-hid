#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "driver/i2c_master.h"
#include "esp_err.h"
#include "sensor_types.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    i2c_master_bus_handle_t bus;
    uint8_t i2c_addr;
    uint32_t i2c_freq_hz;
} mpu6050_config_t;

typedef struct {
    int16_t accel_offset_raw[SENSOR_IMU_AXIS_COUNT];
    int16_t gyro_offset_raw[SENSOR_IMU_AXIS_COUNT];
} mpu6050_offsets_t;

typedef struct mpu6050_dev_t *mpu6050_handle_t;

esp_err_t mpu6050_create(const mpu6050_config_t *config, mpu6050_handle_t *out_handle);
esp_err_t mpu6050_probe(mpu6050_handle_t dev);
esp_err_t mpu6050_init(mpu6050_handle_t dev, uint16_t sample_rate_hz);
esp_err_t mpu6050_enable_dmp(mpu6050_handle_t dev);
esp_err_t mpu6050_auto_calibrate(mpu6050_handle_t dev, mpu6050_offsets_t *out_offsets);
esp_err_t mpu6050_read_frame(mpu6050_handle_t dev, sensor_imu_frame_t *out_frame);

#ifdef __cplusplus
}
#endif
