#include "board_init.h"
#include "ble_service.h"
#include "esp_check.h"
#include "esp_log.h"
#include "gesture_inference.h"
#include "power_manager.h"
#include "sensor_service.h"

static const char *TAG = "app_main";

void app_main(void)
{
    ESP_LOGI(TAG, "ESP32-S3 TinyML gesture wearable boot");
    ESP_LOGI(TAG, "Serial baud rate: 921600");

    ESP_ERROR_CHECK(board_init());
    ESP_ERROR_CHECK(ble_service_start());
    ESP_ERROR_CHECK(gesture_inference_init());
    ESP_ERROR_CHECK(gesture_inference_start());

    const power_manager_config_t power_cfg = {
        .idle_timeout_ms = 60000,
        .enable_deep_sleep = true,
    };
    ESP_ERROR_CHECK(power_manager_start(&power_cfg));

    const sensor_service_config_t sensor_cfg = {
        .sample_rate_hz = 100,
        .window_size = 100,
        .window_step = 20,
        .print_csv = false,
        .enable_dmp = true,
        .auto_calibrate = true,
        .window_callback = gesture_inference_on_window,
        .window_user_ctx = NULL,
    };

    ESP_ERROR_CHECK(sensor_service_start(&sensor_cfg));
}
