#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "esp_err.h"
#include "sensor_types.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef void (*sensor_window_callback_t)(const sensor_imu_window_t *window, void *user_ctx);

typedef struct {
    uint16_t sample_rate_hz;
    uint16_t window_size;
    uint16_t window_step;
    bool print_csv;
    bool enable_dmp;
    bool auto_calibrate;
    sensor_window_callback_t window_callback;
    void *window_user_ctx;
} sensor_service_config_t;

esp_err_t sensor_service_start(const sensor_service_config_t *config);
bool sensor_service_is_running(void);

#ifdef __cplusplus
}
#endif
