#include "mpu6050_driver.h"

#include <math.h>
#include <stdlib.h>
#include <string.h>

#include "esp_check.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "mpu6050_dmp_firmware.h"

static const char *TAG = "mpu6050";

#define MPU6050_REG_XG_OFFS_USRH       0x13
#define MPU6050_REG_YG_OFFS_USRH       0x15
#define MPU6050_REG_ZG_OFFS_USRH       0x17
#define MPU6050_REG_XA_OFFS_H          0x06
#define MPU6050_REG_YA_OFFS_H          0x08
#define MPU6050_REG_ZA_OFFS_H          0x0A
#define MPU6050_REG_SMPLRT_DIV         0x19
#define MPU6050_REG_CONFIG             0x1A
#define MPU6050_REG_GYRO_CONFIG        0x1B
#define MPU6050_REG_ACCEL_CONFIG       0x1C
#define MPU6050_REG_FIFO_EN            0x23
#define MPU6050_REG_INT_ENABLE         0x38
#define MPU6050_REG_INT_STATUS         0x3A
#define MPU6050_REG_ACCEL_XOUT_H       0x3B
#define MPU6050_REG_SIGNAL_PATH_RESET  0x68
#define MPU6050_REG_USER_CTRL          0x6A
#define MPU6050_REG_PWR_MGMT_1         0x6B
#define MPU6050_REG_PWR_MGMT_2         0x6C
#define MPU6050_REG_BANK_SEL           0x6D
#define MPU6050_REG_MEM_START_ADDR     0x6E
#define MPU6050_REG_MEM_R_W            0x6F
#define MPU6050_REG_DMP_CFG_1          0x70
#define MPU6050_REG_DMP_CFG_2          0x71
#define MPU6050_REG_FIFO_COUNTH        0x72
#define MPU6050_REG_FIFO_R_W           0x74
#define MPU6050_REG_WHO_AM_I           0x75

#define MPU6050_EXPECTED_WHO_AM_I      0x68
#define MPU6500_COMPAT_WHO_AM_I        0x70
#define MPU6050_ACCEL_LSB_PER_G        16384.0f
#define MPU6050_GYRO_LSB_PER_DPS       131.0f
#define MPU6050_TEMP_LSB_PER_C         340.0f
#define MPU6050_TEMP_OFFSET_C          36.53f
#define MPU6050_DMP_PACKET_SIZE        42
#define MPU6050_CALIBRATION_SAMPLES    200
#define MPU6050_STATIONARY_SAMPLES     80

struct mpu6050_dev_t {
    i2c_master_dev_handle_t i2c_dev;
    uint16_t sample_rate_hz;
    uint8_t who_am_i;
    bool dmp_enabled;
    mpu6050_offsets_t offsets;
};

static int16_t be16(const uint8_t *data)
{
    return (int16_t)(((uint16_t)data[0] << 8) | data[1]);
}

static esp_err_t write_reg(mpu6050_handle_t dev, uint8_t reg, uint8_t value)
{
    const uint8_t payload[2] = { reg, value };
    return i2c_master_transmit(dev->i2c_dev, payload, sizeof(payload), 50);
}

static esp_err_t write_bytes(mpu6050_handle_t dev, uint8_t reg, const uint8_t *data, size_t len)
{
    uint8_t stack_buf[33];
    uint8_t *payload = stack_buf;
    if (len + 1 > sizeof(stack_buf)) {
        payload = malloc(len + 1);
        ESP_RETURN_ON_FALSE(payload != NULL, ESP_ERR_NO_MEM, TAG, "alloc I2C payload failed");
    }

    payload[0] = reg;
    memcpy(&payload[1], data, len);
    esp_err_t err = i2c_master_transmit(dev->i2c_dev, payload, len + 1, 100);
    if (payload != stack_buf) {
        free(payload);
    }
    return err;
}

static esp_err_t read_bytes(mpu6050_handle_t dev, uint8_t reg, uint8_t *data, size_t len)
{
    return i2c_master_transmit_receive(dev->i2c_dev, &reg, 1, data, len, 100);
}

static esp_err_t write_word(mpu6050_handle_t dev, uint8_t reg, int16_t value)
{
    const uint8_t payload[2] = {
        (uint8_t)(((uint16_t)value >> 8) & 0xFF),
        (uint8_t)((uint16_t)value & 0xFF),
    };
    return write_bytes(dev, reg, payload, sizeof(payload));
}

static esp_err_t read_fifo_count(mpu6050_handle_t dev, uint16_t *out_count)
{
    uint8_t data[2] = {0};
    ESP_RETURN_ON_ERROR(read_bytes(dev, MPU6050_REG_FIFO_COUNTH, data, sizeof(data)), TAG, "read fifo count failed");
    *out_count = ((uint16_t)data[0] << 8) | data[1];
    return ESP_OK;
}

static esp_err_t reset_fifo(mpu6050_handle_t dev)
{
    ESP_RETURN_ON_ERROR(write_reg(dev, MPU6050_REG_USER_CTRL, 0x0C), TAG, "reset fifo failed");
    vTaskDelay(pdMS_TO_TICKS(10));
    if (dev->dmp_enabled) {
        ESP_RETURN_ON_ERROR(write_reg(dev, MPU6050_REG_USER_CTRL, 0xC0), TAG, "enable dmp fifo failed");
    } else {
        ESP_RETURN_ON_ERROR(write_reg(dev, MPU6050_REG_USER_CTRL, 0x40), TAG, "enable fifo failed");
    }
    return ESP_OK;
}

static void quat_to_euler(const sensor_quat_t *q, sensor_euler_t *e)
{
    const float ysqr = q->y * q->y;

    float t0 = 2.0f * (q->w * q->x + q->y * q->z);
    float t1 = 1.0f - 2.0f * (q->x * q->x + ysqr);
    e->roll_deg = atan2f(t0, t1) * 57.2957795f;

    float t2 = 2.0f * (q->w * q->y - q->z * q->x);
    t2 = fminf(fmaxf(t2, -1.0f), 1.0f);
    e->pitch_deg = asinf(t2) * 57.2957795f;

    float t3 = 2.0f * (q->w * q->z + q->x * q->y);
    float t4 = 1.0f - 2.0f * (ysqr + q->z * q->z);
    e->yaw_deg = atan2f(t3, t4) * 57.2957795f;
}

static esp_err_t load_dmp_firmware(mpu6050_handle_t dev)
{
    ESP_RETURN_ON_FALSE(mpu6050_dmp_firmware_size > 0, ESP_ERR_NOT_SUPPORTED, TAG,
                        "DMP firmware blob is empty; fill mpu6050_dmp_firmware.h first");

    size_t offset = 0;
    while (offset < mpu6050_dmp_firmware_size) {
        const uint8_t bank = (uint8_t)(offset / 256);
        const uint8_t bank_offset = (uint8_t)(offset % 256);
        const size_t remaining_in_bank = 256 - bank_offset;
        const size_t remaining_total = mpu6050_dmp_firmware_size - offset;
        const size_t chunk = remaining_total < remaining_in_bank ? remaining_total : remaining_in_bank;

        ESP_RETURN_ON_ERROR(write_reg(dev, MPU6050_REG_BANK_SEL, bank), TAG, "select dmp bank failed");
        ESP_RETURN_ON_ERROR(write_reg(dev, MPU6050_REG_MEM_START_ADDR, bank_offset), TAG, "set dmp mem addr failed");
        ESP_RETURN_ON_ERROR(write_bytes(dev, MPU6050_REG_MEM_R_W, &mpu6050_dmp_firmware[offset], chunk),
                            TAG, "write dmp firmware failed");
        offset += chunk;
    }

    return ESP_OK;
}

static esp_err_t read_dmp_packet(mpu6050_handle_t dev, sensor_imu_frame_t *frame)
{
    uint16_t fifo_count = 0;
    ESP_RETURN_ON_ERROR(read_fifo_count(dev, &fifo_count), TAG, "fifo count failed");
    if (fifo_count < MPU6050_DMP_PACKET_SIZE) {
        frame->dmp_valid = false;
        return ESP_OK;
    }
    if (fifo_count > 1024 - MPU6050_DMP_PACKET_SIZE) {
        ESP_LOGW(TAG, "FIFO overflow-ish count=%u, resetting", fifo_count);
        return reset_fifo(dev);
    }

    uint8_t packet[MPU6050_DMP_PACKET_SIZE] = {0};
    while (fifo_count >= MPU6050_DMP_PACKET_SIZE) {
        ESP_RETURN_ON_ERROR(read_bytes(dev, MPU6050_REG_FIFO_R_W, packet, sizeof(packet)), TAG, "read dmp packet failed");
        fifo_count -= MPU6050_DMP_PACKET_SIZE;
    }

    const int32_t qw = (int32_t)(((uint32_t)packet[0] << 24) | ((uint32_t)packet[1] << 16) | ((uint32_t)packet[2] << 8) | packet[3]);
    const int32_t qx = (int32_t)(((uint32_t)packet[4] << 24) | ((uint32_t)packet[5] << 16) | ((uint32_t)packet[6] << 8) | packet[7]);
    const int32_t qy = (int32_t)(((uint32_t)packet[8] << 24) | ((uint32_t)packet[9] << 16) | ((uint32_t)packet[10] << 8) | packet[11]);
    const int32_t qz = (int32_t)(((uint32_t)packet[12] << 24) | ((uint32_t)packet[13] << 16) | ((uint32_t)packet[14] << 8) | packet[15]);

    frame->quat.w = (float)qw / 1073741824.0f;
    frame->quat.x = (float)qx / 1073741824.0f;
    frame->quat.y = (float)qy / 1073741824.0f;
    frame->quat.z = (float)qz / 1073741824.0f;
    quat_to_euler(&frame->quat, &frame->euler);
    frame->dmp_valid = true;
    return ESP_OK;
}

esp_err_t mpu6050_create(const mpu6050_config_t *config, mpu6050_handle_t *out_handle)
{
    ESP_RETURN_ON_FALSE(config != NULL && out_handle != NULL && config->bus != NULL, ESP_ERR_INVALID_ARG,
                        TAG, "invalid create args");

    mpu6050_handle_t dev = calloc(1, sizeof(*dev));
    ESP_RETURN_ON_FALSE(dev != NULL, ESP_ERR_NO_MEM, TAG, "alloc device failed");

    const i2c_device_config_t dev_cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = config->i2c_addr,
        .scl_speed_hz = config->i2c_freq_hz,
    };

    esp_err_t err = i2c_master_bus_add_device(config->bus, &dev_cfg, &dev->i2c_dev);
    if (err != ESP_OK) {
        free(dev);
        return err;
    }

    *out_handle = dev;
    return ESP_OK;
}

esp_err_t mpu6050_probe(mpu6050_handle_t dev)
{
    ESP_RETURN_ON_FALSE(dev != NULL, ESP_ERR_INVALID_ARG, TAG, "invalid device");

    uint8_t who_am_i = 0;
    ESP_RETURN_ON_ERROR(read_bytes(dev, MPU6050_REG_WHO_AM_I, &who_am_i, 1), TAG, "read WHO_AM_I failed");
    ESP_RETURN_ON_FALSE(who_am_i == MPU6050_EXPECTED_WHO_AM_I || who_am_i == MPU6500_COMPAT_WHO_AM_I,
                        ESP_ERR_NOT_FOUND, TAG, "unexpected WHO_AM_I=0x%02x", who_am_i);

    dev->who_am_i = who_am_i;
    if (who_am_i == MPU6500_COMPAT_WHO_AM_I) {
        ESP_LOGW(TAG, "WHO_AM_I=0x70, detected MPU6500/MPU9250-compatible IMU; raw accel/gyro enabled, MPU6050 DMP disabled");
    } else {
        ESP_LOGI(TAG, "MPU6050 detected WHO_AM_I=0x%02x", who_am_i);
    }
    return ESP_OK;
}

esp_err_t mpu6050_init(mpu6050_handle_t dev, uint16_t sample_rate_hz)
{
    ESP_RETURN_ON_FALSE(dev != NULL && sample_rate_hz > 0, ESP_ERR_INVALID_ARG, TAG, "invalid init args");
    dev->sample_rate_hz = sample_rate_hz;

    ESP_RETURN_ON_ERROR(write_reg(dev, MPU6050_REG_PWR_MGMT_1, 0x80), TAG, "device reset failed");
    vTaskDelay(pdMS_TO_TICKS(100));
    ESP_RETURN_ON_ERROR(write_reg(dev, MPU6050_REG_PWR_MGMT_1, 0x01), TAG, "set clock source failed");
    ESP_RETURN_ON_ERROR(write_reg(dev, MPU6050_REG_PWR_MGMT_2, 0x00), TAG, "enable axes failed");
    ESP_RETURN_ON_ERROR(write_reg(dev, MPU6050_REG_SIGNAL_PATH_RESET, 0x07), TAG, "signal path reset failed");
    vTaskDelay(pdMS_TO_TICKS(10));

    const uint8_t divider = (uint8_t)((1000 / sample_rate_hz) - 1);
    ESP_RETURN_ON_ERROR(write_reg(dev, MPU6050_REG_SMPLRT_DIV, divider), TAG, "set sample divider failed");
    ESP_RETURN_ON_ERROR(write_reg(dev, MPU6050_REG_CONFIG, 0x03), TAG, "set dlpf failed");
    ESP_RETURN_ON_ERROR(write_reg(dev, MPU6050_REG_GYRO_CONFIG, 0x00), TAG, "set gyro range failed");
    ESP_RETURN_ON_ERROR(write_reg(dev, MPU6050_REG_ACCEL_CONFIG, 0x00), TAG, "set accel range failed");
    ESP_RETURN_ON_ERROR(write_reg(dev, MPU6050_REG_INT_ENABLE, 0x01), TAG, "enable data ready int failed");
    ESP_RETURN_ON_ERROR(write_reg(dev, MPU6050_REG_FIFO_EN, 0x00), TAG, "disable fifo failed");
    ESP_RETURN_ON_ERROR(write_reg(dev, MPU6050_REG_USER_CTRL, 0x00), TAG, "disable user ctrl failed");

    ESP_LOGI(TAG, "MPU6050 configured: %uHz accel=+-2g gyro=+-250dps DLPF=42Hz", sample_rate_hz);
    return ESP_OK;
}

esp_err_t mpu6050_enable_dmp(mpu6050_handle_t dev)
{
    ESP_RETURN_ON_FALSE(dev != NULL, ESP_ERR_INVALID_ARG, TAG, "invalid device");
    ESP_RETURN_ON_FALSE(dev->who_am_i == MPU6050_EXPECTED_WHO_AM_I, ESP_ERR_NOT_SUPPORTED, TAG,
                        "DMP disabled because detected IMU WHO_AM_I=0x%02x is not MPU6050", dev->who_am_i);

    ESP_RETURN_ON_ERROR(write_reg(dev, MPU6050_REG_USER_CTRL, 0x00), TAG, "disable user ctrl failed");
    ESP_RETURN_ON_ERROR(write_reg(dev, MPU6050_REG_FIFO_EN, 0x00), TAG, "disable fifo failed");
    ESP_RETURN_ON_ERROR(load_dmp_firmware(dev), TAG, "load dmp firmware failed");

    ESP_RETURN_ON_ERROR(write_reg(dev, MPU6050_REG_DMP_CFG_1, 0x03), TAG, "set dmp cfg1 failed");
    ESP_RETURN_ON_ERROR(write_reg(dev, MPU6050_REG_DMP_CFG_2, 0x00), TAG, "set dmp cfg2 failed");
    ESP_RETURN_ON_ERROR(write_reg(dev, MPU6050_REG_INT_ENABLE, 0x02), TAG, "enable dmp int failed");
    ESP_RETURN_ON_ERROR(write_reg(dev, MPU6050_REG_USER_CTRL, 0xC0), TAG, "enable dmp and fifo failed");

    dev->dmp_enabled = true;
    ESP_LOGI(TAG, "MPU6050 DMP enabled");
    return ESP_OK;
}

static esp_err_t read_raw_no_dmp(mpu6050_handle_t dev, sensor_imu_frame_t *frame)
{
    uint8_t data[14] = {0};
    ESP_RETURN_ON_ERROR(read_bytes(dev, MPU6050_REG_ACCEL_XOUT_H, data, sizeof(data)), TAG, "read raw imu failed");

    frame->accel_raw[0] = be16(&data[0]);
    frame->accel_raw[1] = be16(&data[2]);
    frame->accel_raw[2] = be16(&data[4]);
    frame->temperature_raw = be16(&data[6]);
    frame->gyro_raw[0] = be16(&data[8]);
    frame->gyro_raw[1] = be16(&data[10]);
    frame->gyro_raw[2] = be16(&data[12]);
    return ESP_OK;
}

static void apply_offsets_and_scale(mpu6050_handle_t dev, sensor_imu_frame_t *frame)
{
    for (int i = 0; i < SENSOR_IMU_AXIS_COUNT; ++i) {
        const int16_t accel_corr = frame->accel_raw[i] - dev->offsets.accel_offset_raw[i];
        const int16_t gyro_corr = frame->gyro_raw[i] - dev->offsets.gyro_offset_raw[i];
        frame->accel_g[i] = (float)accel_corr / MPU6050_ACCEL_LSB_PER_G;
        frame->gyro_dps[i] = (float)gyro_corr / MPU6050_GYRO_LSB_PER_DPS;
    }
    frame->temperature_c = ((float)frame->temperature_raw / MPU6050_TEMP_LSB_PER_C) + MPU6050_TEMP_OFFSET_C;
}

static esp_err_t stationary_check(mpu6050_handle_t dev)
{
    int64_t sum_accel[SENSOR_IMU_AXIS_COUNT] = {0};
    int64_t sum_gyro[SENSOR_IMU_AXIS_COUNT] = {0};
    int64_t sum_accel_sq[SENSOR_IMU_AXIS_COUNT] = {0};
    int64_t sum_gyro_sq[SENSOR_IMU_AXIS_COUNT] = {0};

    for (int i = 0; i < MPU6050_STATIONARY_SAMPLES; ++i) {
        sensor_imu_frame_t frame = {0};
        ESP_RETURN_ON_ERROR(read_raw_no_dmp(dev, &frame), TAG, "stationary read failed");
        for (int axis = 0; axis < SENSOR_IMU_AXIS_COUNT; ++axis) {
            sum_accel[axis] += frame.accel_raw[axis];
            sum_gyro[axis] += frame.gyro_raw[axis];
            sum_accel_sq[axis] += (int64_t)frame.accel_raw[axis] * frame.accel_raw[axis];
            sum_gyro_sq[axis] += (int64_t)frame.gyro_raw[axis] * frame.gyro_raw[axis];
        }
        vTaskDelay(pdMS_TO_TICKS(10));
    }

    for (int axis = 0; axis < SENSOR_IMU_AXIS_COUNT; ++axis) {
        const float accel_mean = (float)sum_accel[axis] / MPU6050_STATIONARY_SAMPLES;
        const float gyro_mean = (float)sum_gyro[axis] / MPU6050_STATIONARY_SAMPLES;
        const float accel_var = ((float)sum_accel_sq[axis] / MPU6050_STATIONARY_SAMPLES) - accel_mean * accel_mean;
        const float gyro_var = ((float)sum_gyro_sq[axis] / MPU6050_STATIONARY_SAMPLES) - gyro_mean * gyro_mean;
        if (accel_var > 90000.0f || gyro_var > 400.0f) {
            ESP_LOGW(TAG, "not stationary axis=%d accel_var=%.1f gyro_var=%.1f", axis, accel_var, gyro_var);
            return ESP_ERR_INVALID_STATE;
        }
    }

    return ESP_OK;
}

esp_err_t mpu6050_auto_calibrate(mpu6050_handle_t dev, mpu6050_offsets_t *out_offsets)
{
    ESP_RETURN_ON_FALSE(dev != NULL, ESP_ERR_INVALID_ARG, TAG, "invalid device");

    ESP_LOGI(TAG, "checking stationary state before calibration");
    ESP_RETURN_ON_ERROR(stationary_check(dev), TAG, "device is moving; skip auto calibration");

    int64_t sum_accel[SENSOR_IMU_AXIS_COUNT] = {0};
    int64_t sum_gyro[SENSOR_IMU_AXIS_COUNT] = {0};

    for (int i = 0; i < MPU6050_CALIBRATION_SAMPLES; ++i) {
        sensor_imu_frame_t frame = {0};
        ESP_RETURN_ON_ERROR(read_raw_no_dmp(dev, &frame), TAG, "calibration read failed");
        for (int axis = 0; axis < SENSOR_IMU_AXIS_COUNT; ++axis) {
            sum_accel[axis] += frame.accel_raw[axis];
            sum_gyro[axis] += frame.gyro_raw[axis];
        }
        vTaskDelay(pdMS_TO_TICKS(10));
    }

    for (int axis = 0; axis < SENSOR_IMU_AXIS_COUNT; ++axis) {
        dev->offsets.accel_offset_raw[axis] = (int16_t)(sum_accel[axis] / MPU6050_CALIBRATION_SAMPLES);
        dev->offsets.gyro_offset_raw[axis] = (int16_t)(sum_gyro[axis] / MPU6050_CALIBRATION_SAMPLES);
    }

    dev->offsets.accel_offset_raw[2] -= (int16_t)MPU6050_ACCEL_LSB_PER_G;

    ESP_RETURN_ON_ERROR(write_word(dev, MPU6050_REG_XG_OFFS_USRH, (int16_t)(-dev->offsets.gyro_offset_raw[0] / 4)),
                        TAG, "write gyro x offset failed");
    ESP_RETURN_ON_ERROR(write_word(dev, MPU6050_REG_YG_OFFS_USRH, (int16_t)(-dev->offsets.gyro_offset_raw[1] / 4)),
                        TAG, "write gyro y offset failed");
    ESP_RETURN_ON_ERROR(write_word(dev, MPU6050_REG_ZG_OFFS_USRH, (int16_t)(-dev->offsets.gyro_offset_raw[2] / 4)),
                        TAG, "write gyro z offset failed");
    ESP_RETURN_ON_ERROR(write_word(dev, MPU6050_REG_XA_OFFS_H, (int16_t)(-dev->offsets.accel_offset_raw[0] / 8)),
                        TAG, "write accel x offset failed");
    ESP_RETURN_ON_ERROR(write_word(dev, MPU6050_REG_YA_OFFS_H, (int16_t)(-dev->offsets.accel_offset_raw[1] / 8)),
                        TAG, "write accel y offset failed");
    ESP_RETURN_ON_ERROR(write_word(dev, MPU6050_REG_ZA_OFFS_H, (int16_t)(-dev->offsets.accel_offset_raw[2] / 8)),
                        TAG, "write accel z offset failed");

    if (out_offsets != NULL) {
        *out_offsets = dev->offsets;
    }

    ESP_LOGI(TAG, "calibration offsets accel=[%d,%d,%d] gyro=[%d,%d,%d]",
             dev->offsets.accel_offset_raw[0], dev->offsets.accel_offset_raw[1], dev->offsets.accel_offset_raw[2],
             dev->offsets.gyro_offset_raw[0], dev->offsets.gyro_offset_raw[1], dev->offsets.gyro_offset_raw[2]);
    return ESP_OK;
}

esp_err_t mpu6050_read_frame(mpu6050_handle_t dev, sensor_imu_frame_t *out_frame)
{
    ESP_RETURN_ON_FALSE(dev != NULL && out_frame != NULL, ESP_ERR_INVALID_ARG, TAG, "invalid read args");

    memset(out_frame, 0, sizeof(*out_frame));
    ESP_RETURN_ON_ERROR(read_raw_no_dmp(dev, out_frame), TAG, "raw frame read failed");
    apply_offsets_and_scale(dev, out_frame);

    if (dev->dmp_enabled) {
        esp_err_t dmp_err = read_dmp_packet(dev, out_frame);
        if (dmp_err != ESP_OK) {
            ESP_LOGW(TAG, "DMP packet read failed: %s", esp_err_to_name(dmp_err));
            out_frame->dmp_valid = false;
        }
    }

    return ESP_OK;
}
