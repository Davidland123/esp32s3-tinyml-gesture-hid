#pragma once

#include <stddef.h>
#include <stdint.h>

/*
 * MPU6050 DMP firmware is vendor/provenance sensitive, so this generated project
 * does not include a binary blob.
 *
 * To enable hardware DMP loading, replace this placeholder with the firmware
 * byte array allowed by your project/license, for example:
 *
 *   static const uint8_t mpu6050_dmp_firmware[] = { ... };
 *   static const size_t mpu6050_dmp_firmware_size = sizeof(mpu6050_dmp_firmware);
 *
 * The driver will return ESP_ERR_NOT_SUPPORTED until the size is non-zero.
 */
static const uint8_t mpu6050_dmp_firmware[1] = {0};
static const size_t mpu6050_dmp_firmware_size = 0;
