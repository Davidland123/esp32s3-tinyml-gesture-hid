#pragma once

#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

esp_err_t ble_service_start(void);
esp_err_t ble_service_notify_gesture(const char *label, const char *action, float score);
esp_err_t ble_service_send_media_action(const char *action);

#ifdef __cplusplus
}
#endif
