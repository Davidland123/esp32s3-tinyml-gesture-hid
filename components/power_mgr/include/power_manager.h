#pragma once

#include <stdint.h>
#include <stdbool.h>

#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    uint32_t idle_timeout_ms;
    bool enable_deep_sleep;
} power_manager_config_t;

esp_err_t power_manager_start(const power_manager_config_t *config);
void power_manager_notify_activity(void);

#ifdef __cplusplus
}
#endif
