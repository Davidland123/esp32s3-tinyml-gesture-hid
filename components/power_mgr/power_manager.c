#include "power_manager.h"

#include <stdbool.h>
#include <inttypes.h>

#include "board_config.h"
#include "driver/gpio.h"
#include "esp_check.h"
#include "esp_log.h"
#include "esp_sleep.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char *TAG = "power_manager";

#define POWER_TASK_STACK_SIZE 3072
#define POWER_TASK_PRIORITY   4
#define POWER_CHECK_PERIOD_MS 1000
#define POWER_DEFAULT_IDLE_TIMEOUT_MS 60000

typedef struct {
    power_manager_config_t cfg;
    TaskHandle_t task;
    int64_t last_activity_us;
    bool running;
} power_manager_ctx_t;

static power_manager_ctx_t s_ctx;

static uint32_t normalized_idle_timeout_ms(uint32_t requested)
{
    return requested == 0 ? POWER_DEFAULT_IDLE_TIMEOUT_MS : requested;
}

void power_manager_notify_activity(void)
{
    s_ctx.last_activity_us = esp_timer_get_time();
}

static esp_err_t configure_deep_sleep_wakeup(void)
{
    const gpio_config_t wake_cfg = {
        .pin_bit_mask = 1ULL << BOARD_WAKEUP_GPIO,
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    ESP_RETURN_ON_ERROR(gpio_config(&wake_cfg), TAG, "configure wake gpio failed");

    ESP_RETURN_ON_ERROR(esp_sleep_enable_ext0_wakeup(BOARD_WAKEUP_GPIO, 0),
                        TAG, "enable ext0 wakeup failed");
    return ESP_OK;
}

static void enter_deep_sleep(uint32_t idle_ms)
{
    ESP_LOGW(TAG, "enter deep sleep after idle=%" PRIu32 "ms, wakeup GPIO=%d active-low",
             idle_ms,
             BOARD_WAKEUP_GPIO);
    vTaskDelay(pdMS_TO_TICKS(100));
    esp_deep_sleep_start();
}

static void power_task(void *arg)
{
    power_manager_ctx_t *ctx = (power_manager_ctx_t *)arg;
    ESP_LOGI(TAG, "power_task started deep_sleep=%d idle_timeout=%" PRIu32 "ms wake_gpio=%d",
             ctx->cfg.enable_deep_sleep ? 1 : 0,
             ctx->cfg.idle_timeout_ms,
             BOARD_WAKEUP_GPIO);

    while (true) {
        vTaskDelay(pdMS_TO_TICKS(POWER_CHECK_PERIOD_MS));

        const int64_t now_us = esp_timer_get_time();
        const uint32_t idle_ms = (uint32_t)((now_us - ctx->last_activity_us) / 1000);

        if (ctx->cfg.enable_deep_sleep && idle_ms >= ctx->cfg.idle_timeout_ms) {
            enter_deep_sleep(idle_ms);
        }
    }
}

esp_err_t power_manager_start(const power_manager_config_t *config)
{
    ESP_RETURN_ON_FALSE(config != NULL, ESP_ERR_INVALID_ARG, TAG, "config is NULL");
    ESP_RETURN_ON_FALSE(!s_ctx.running, ESP_ERR_INVALID_STATE, TAG, "power manager already running");

    s_ctx.cfg = *config;
    s_ctx.cfg.idle_timeout_ms = normalized_idle_timeout_ms(config->idle_timeout_ms);
    s_ctx.last_activity_us = esp_timer_get_time();

    ESP_RETURN_ON_ERROR(configure_deep_sleep_wakeup(), TAG, "configure deep sleep wakeup failed");

    BaseType_t ok = xTaskCreate(power_task, "power_task", POWER_TASK_STACK_SIZE, &s_ctx,
                                POWER_TASK_PRIORITY, &s_ctx.task);
    ESP_RETURN_ON_FALSE(ok == pdPASS, ESP_ERR_NO_MEM, TAG, "create power task failed");

    s_ctx.running = true;
    return ESP_OK;
}
