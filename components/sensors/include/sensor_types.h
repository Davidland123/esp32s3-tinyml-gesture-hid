#pragma once

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define SENSOR_IMU_AXIS_COUNT       3
#define SENSOR_IMU_FEATURE_COUNT    6

typedef struct {
    float w;
    float x;
    float y;
    float z;
} sensor_quat_t;

typedef struct {
    float roll_deg;
    float pitch_deg;
    float yaw_deg;
} sensor_euler_t;

typedef struct {
    int64_t timestamp_us;
    uint32_t sequence;

    int16_t accel_raw[SENSOR_IMU_AXIS_COUNT];
    int16_t gyro_raw[SENSOR_IMU_AXIS_COUNT];
    int16_t temperature_raw;

    float accel_g[SENSOR_IMU_AXIS_COUNT];
    float gyro_dps[SENSOR_IMU_AXIS_COUNT];
    float temperature_c;

    sensor_quat_t quat;
    sensor_euler_t euler;
    bool dmp_valid;
} sensor_imu_frame_t;

typedef struct {
    uint32_t start_sequence;
    uint32_t end_sequence;
    uint16_t sample_count;
    sensor_imu_frame_t *samples;
} sensor_imu_window_t;

#ifdef __cplusplus
}
#endif
