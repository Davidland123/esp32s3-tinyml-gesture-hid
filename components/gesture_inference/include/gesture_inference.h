#pragma once

#include "esp_err.h"
#include "sensor_types.h"

#ifdef __cplusplus
extern "C" {
#endif

esp_err_t gesture_inference_init(void);
esp_err_t gesture_inference_start(void);
void gesture_inference_on_window(const sensor_imu_window_t *window, void *user_ctx);

#ifdef __cplusplus
}
#endif
