#pragma once

#include "driver/gpio.h"
#include "driver/i2c_master.h"

#ifdef __cplusplus
extern "C" {
#endif

#define BOARD_I2C_PORT              I2C_NUM_0
#define BOARD_I2C_SDA_GPIO          GPIO_NUM_8
#define BOARD_I2C_SCL_GPIO          GPIO_NUM_9
#define BOARD_I2C_FREQ_HZ           400000

#define BOARD_MPU6050_INT_GPIO      GPIO_NUM_4
#define BOARD_MPU6050_I2C_ADDR      0x68

#define BOARD_WAKEUP_GPIO           GPIO_NUM_7

#define BOARD_SERIAL_BAUD_RATE      921600

#ifdef __cplusplus
}
#endif
