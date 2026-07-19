#include "board_init.h"

#include "board_config.h"
#include "driver/gpio.h"
#include "driver/uart.h"
#include "esp_check.h"
#include "esp_log.h"

static const char *TAG = "board_init";
static i2c_master_bus_handle_t s_i2c_bus;

static esp_err_t board_uart_init(void)
{
    ESP_RETURN_ON_ERROR(uart_set_baudrate(UART_NUM_0, BOARD_SERIAL_BAUD_RATE),
                        TAG, "set console UART baudrate failed");
    ESP_LOGI(TAG, "UART0 baud rate set to %d", BOARD_SERIAL_BAUD_RATE);
    return ESP_OK;
}

static esp_err_t board_i2c_init(void)
{
    if (s_i2c_bus != NULL) {
        return ESP_OK;
    }

    const i2c_master_bus_config_t i2c_bus_config = {
        .i2c_port = BOARD_I2C_PORT,
        .sda_io_num = BOARD_I2C_SDA_GPIO,
        .scl_io_num = BOARD_I2C_SCL_GPIO,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true,
    };

    ESP_RETURN_ON_ERROR(i2c_new_master_bus(&i2c_bus_config, &s_i2c_bus), TAG, "create I2C bus failed");
    ESP_LOGI(TAG, "I2C%d initialized: SDA=%d SCL=%d %dHz",
             BOARD_I2C_PORT, BOARD_I2C_SDA_GPIO, BOARD_I2C_SCL_GPIO, BOARD_I2C_FREQ_HZ);
    return ESP_OK;
}

static esp_err_t board_gpio_init(void)
{
    const gpio_config_t mpu_int_config = {
        .pin_bit_mask = 1ULL << BOARD_MPU6050_INT_GPIO,
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };

    ESP_RETURN_ON_ERROR(gpio_config(&mpu_int_config), TAG, "configure MPU6050 INT gpio failed");
    return ESP_OK;
}

esp_err_t board_init(void)
{
    ESP_RETURN_ON_ERROR(board_uart_init(), TAG, "UART init failed");
    ESP_RETURN_ON_ERROR(board_i2c_init(), TAG, "I2C init failed");
    ESP_RETURN_ON_ERROR(board_gpio_init(), TAG, "GPIO init failed");
    return ESP_OK;
}

i2c_master_bus_handle_t board_i2c_get_bus(void)
{
    return s_i2c_bus;
}
